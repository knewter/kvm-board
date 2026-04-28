#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "pyyaml>=6.0",
# ]
# ///
"""
Hyperparameter sweep harness for the kvm-board zero-state pipeline.

Goal: answer three concrete questions —
  1. Can we converge to 0/0 faster than the current default
     (seed=42, rounds=1, max_iters=2000, total_ms ~= 665000)?
  2. At what setting does the score start regressing?
  3. Which subsystem stages dominate runtime — placement, routing, DRC, or
     finalize/extract?

The harness:
  * Reads a sweep spec from a YAML file (-c) or builds one from CLI flags.
  * Spawns `target/release/pipeline ... --json-out ...` for each
    combination, writing per-run results to `bench-results/`.
  * Skips runs whose `(git_sha, config, env_hash)` triple already has a
    result on disk — make it resumable.
  * Optionally runs combinations in parallel (`-j N`).
  * Aggregates everything into a single
    `bench-results/sweep-<sweep-name>-<unix_ts>.json` summary that the
    `/sweeps` dev page consumes via `import.meta.glob`.

Example:
  scripts/bench/sweep.py -c scripts/bench/sweeps/converge.yaml -j 2
  scripts/bench/sweep.py --name quick --seeds 42,43 --max-iters 500,1000

The harness deliberately does NOT use `mise run pipeline:zero` because we
need to control router env vars per-combination and inject `--stage-timing`.
"""

from __future__ import annotations

import argparse
import concurrent.futures as cf
import hashlib
import itertools
import json
import os
import shlex
import shutil
import subprocess
import sys
import time
from dataclasses import dataclass, field, asdict
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[2]
BENCH_DIR = REPO_ROOT / "bench-results"
DESIGN_TOML = REPO_ROOT / "hardware" / "design" / "kehvm.toml"
PIPELINE_BIN = REPO_ROOT / "target" / "release" / "pipeline"

# Recognised env-var knobs the sweep can override per combination. Used both
# for hashing and to filter unknown keys from the YAML spec early.
KNOWN_ENV_KNOBS = {
    "ROUTER_ENDPOINT_ACCESS",
    "ROUTER_GLOBAL_CAPACITY",
    "ROUTER_GLOBAL_CAPACITY_COST",
    "ROUTER_GLOBAL_CAPACITY_STRENGTH",
    "ROUTER_HARDENING_GUIDE_STRENGTH",
    "ROUTER_HARDENING_ORDER",
    "ROUTER_COARSE_GUIDE_MIN_MM",
    "ROUTER_COARSE_PATCH",
    "ROUTER_GUIDE_FIRST",
    "ROUTER_ROUTE_INTENT_STRENGTH",
    "ROUTER_ROUTE_INTENT_CENTERLINE_GAP_MM",
    "ROUTER_ALLOW_BLOCKED_ENDPOINT_PHANTOM",
    "ROUTER_SELECT_SOFT_BEST",
    "DIFF_PAIR_TWIN",
    "LSHAPE_STRENGTH",
    "PATHFINDER_PASSES",
    "SOFT_OBSTACLES",
    "KVM_RECURSIVE_SHOVE",
    "KVM_RECURSIVE_SHOVE_DEPTH",
    "KVM_FINAL_GEOMETRY_SANITIZER",
    "KVM_FINAL_VIA_TRACK_SWEEP",
    "KVM_FINAL_TRACE_PAD_SWEEP",
    "KVM_POST_RESCUE_TRACE_VIA_SWEEP",
    "KVM_RESCUE_PROXY_SCORE_GUARD",
    "KVM_RESCUE_GEOMETRY_VALIDATION",
    "PIPELINE_SAME_ROUND_SHORT_VIA_DROP",
    "PIPELINE_SAME_ROUND_SHORT_TRACK_DROP",
    "PIPELINE_SAME_ROUND_SHORT_REPAIR",
    "PIPELINE_SAME_ROUND_DIRECT_UNCONNECTED_PATCH",
    "PIPELINE_SAME_ROUND_NET_COMPONENT_PATCH",
    "ROTATION_HINTS_APPLY",
    "FORCE_BGA_ROTATION",
    "ROTATION_HINT_METRIC",
}


@dataclass
class Combo:
    """One concrete pipeline configuration."""

    seed: int
    rounds: int
    max_iters: int
    env: dict[str, str] = field(default_factory=dict)
    stage_timing: bool = True

    def env_hash(self) -> str:
        if not self.env:
            return "noenv"
        s = ",".join(f"{k}={self.env[k]}" for k in sorted(self.env))
        return hashlib.sha1(s.encode()).hexdigest()[:8]

    def label(self) -> str:
        base = f"s{self.seed}-r{self.rounds}-i{self.max_iters}"
        if self.env:
            base += f"-e{self.env_hash()}"
        return base


@dataclass
class RunResult:
    combo: Combo
    json_path: Path
    success: bool
    score: float | None
    total_ms: int | None
    routes_ok: int | None
    routes_failed: int | None
    vias: int | None
    drc_shorts: int | None
    drc_unconnected: int | None
    stages: dict[str, int] | None
    skipped: bool = False
    error: str | None = None


def git_sha() -> str:
    try:
        out = subprocess.check_output(
            ["git", "rev-parse", "--short", "HEAD"], cwd=REPO_ROOT, text=True
        ).strip()
        return out or "nogit"
    except Exception:
        return "nogit"


def load_spec(path: Path) -> dict[str, Any]:
    text = path.read_text()
    if path.suffix in {".yaml", ".yml"}:
        try:
            import yaml  # type: ignore
        except ImportError:
            print("error: PyYAML not installed; install via uv pip install pyyaml", file=sys.stderr)
            sys.exit(2)
        return yaml.safe_load(text)
    if path.suffix == ".json":
        return json.loads(text)
    if path.suffix == ".toml":
        try:
            import tomllib
        except ImportError:
            import tomli as tomllib  # type: ignore
        return tomllib.loads(text)
    raise SystemExit(f"unknown spec format: {path}")


def expand_combos(spec: dict[str, Any]) -> list[Combo]:
    seeds = spec.get("seeds") or [42]
    rounds_list = spec.get("rounds") or [1]
    max_iters_list = spec.get("max_iters") or [2000]
    env_grid: dict[str, list[str]] = spec.get("env") or {}

    # Filter to known knobs (warn on unknown)
    cleaned_env: dict[str, list[str]] = {}
    for k, v in env_grid.items():
        if k not in KNOWN_ENV_KNOBS:
            print(f"warning: unknown env knob {k!r} (still applied)", file=sys.stderr)
        cleaned_env[k] = [str(x) for x in (v if isinstance(v, list) else [v])]

    env_keys = list(cleaned_env.keys())
    env_value_grid = [cleaned_env[k] for k in env_keys]
    env_combos = list(itertools.product(*env_value_grid)) if env_keys else [()]

    combos: list[Combo] = []
    stage_timing_default = bool(spec.get("stage_timing", True))
    for seed, rounds, mi, env_tuple in itertools.product(
        seeds, rounds_list, max_iters_list, env_combos
    ):
        env = {k: v for k, v in zip(env_keys, env_tuple)}
        combos.append(
            Combo(
                seed=int(seed),
                rounds=int(rounds),
                max_iters=int(mi),
                env=env,
                stage_timing=stage_timing_default,
            )
        )
    return combos


def existing_result(combo: Combo, sha: str) -> Path | None:
    """Look for a per-run JSON matching (sha, combo) on disk."""
    pattern = f"{sha}-{combo.label()}-*.json"
    matches = sorted(BENCH_DIR.glob(pattern))
    if not matches:
        return None
    # Validate at least one parses cleanly
    for m in matches:
        try:
            data = json.loads(m.read_text())
            if (
                data.get("config", {}).get("seed") == combo.seed
                and data.get("config", {}).get("rounds") == combo.rounds
                and data.get("config", {}).get("max_iters") == combo.max_iters
            ):
                return m
        except Exception:
            continue
    return None


def parse_result_json(combo: Combo, path: Path) -> RunResult:
    try:
        data = json.loads(path.read_text())
    except Exception as e:
        return RunResult(
            combo=combo,
            json_path=path,
            success=False,
            score=None,
            total_ms=None,
            routes_ok=None,
            routes_failed=None,
            vias=None,
            drc_shorts=None,
            drc_unconnected=None,
            stages=None,
            error=f"parse: {e}",
        )

    rounds = data.get("rounds") or []
    best_round_idx = data.get("best_round", 0)
    if best_round_idx < len(rounds):
        r = rounds[best_round_idx]
    elif rounds:
        r = rounds[-1]
    else:
        r = {}

    drc = r.get("drc") or {}
    stages = None
    # Aggregate stage timings across all rounds (sum) when present
    if any("stages" in rr for rr in rounds):
        agg: dict[str, int] = {
            "placement_ms": 0,
            "routing_ms": 0,
            "drc_ms": 0,
            "finalize_ms": 0,
            "extract_pads_ms": 0,
        }
        for rr in rounds:
            st = rr.get("stages") or {}
            for k in agg:
                agg[k] += int(st.get(k, 0))
        stages = agg

    return RunResult(
        combo=combo,
        json_path=path,
        success=True,
        score=float(data.get("best_score", r.get("score", 0.0))),
        total_ms=int(data.get("total_ms", r.get("elapsed_ms", 0))),
        routes_ok=int(r.get("routes_ok", 0)),
        routes_failed=int(r.get("routes_failed", 0)),
        vias=int(r.get("vias", 0)),
        drc_shorts=int(drc.get("shorts")) if drc else None,
        drc_unconnected=int(drc.get("unconnected")) if drc else None,
        stages=stages,
    )


def run_one(combo: Combo, sha: str, force: bool, dry_run: bool) -> RunResult:
    BENCH_DIR.mkdir(parents=True, exist_ok=True)

    if not force:
        prior = existing_result(combo, sha)
        if prior is not None:
            res = parse_result_json(combo, prior)
            res.skipped = True
            return res

    ts = int(time.time())
    run_id = f"{sha}-{combo.label()}-{ts}"
    tmp_dir = Path("/tmp/kvm-bench") / run_id
    tmp_dir.mkdir(parents=True, exist_ok=True)
    pcb_out = tmp_dir / "board.kicad_pcb"
    json_out = BENCH_DIR / f"{run_id}.json"
    stderr_out = tmp_dir / "stderr.log"
    stdout_out = tmp_dir / "stdout.log"

    cmd = [
        str(PIPELINE_BIN),
        str(DESIGN_TOML),
        str(pcb_out),
        "--rounds", str(combo.rounds),
        "--seed", str(combo.seed),
        "--max-iters", str(combo.max_iters),
        "--json-out", str(json_out),
        "--no-finalize",
    ]
    if combo.stage_timing:
        cmd.append("--stage-timing")

    env = os.environ.copy()
    env.update(combo.env)

    if dry_run:
        env_str = " ".join(f"{k}={shlex.quote(v)}" for k, v in combo.env.items())
        print(f"DRY: {env_str + ' ' if env_str else ''}{shlex.join(cmd)}")
        return RunResult(
            combo=combo,
            json_path=json_out,
            success=False,
            score=None,
            total_ms=None,
            routes_ok=None,
            routes_failed=None,
            vias=None,
            drc_shorts=None,
            drc_unconnected=None,
            stages=None,
            skipped=True,
            error="dry-run",
        )

    started = time.monotonic()
    print(f"[run] {combo.label()} ...", flush=True)
    with stderr_out.open("wb") as ferr, stdout_out.open("wb") as fout:
        proc = subprocess.run(cmd, env=env, stderr=ferr, stdout=fout, cwd=REPO_ROOT)
    wall = time.monotonic() - started

    if proc.returncode != 0:
        print(f"[fail] {combo.label()} (exit {proc.returncode}, {wall:.1f}s)")
        return RunResult(
            combo=combo,
            json_path=json_out,
            success=False,
            score=None,
            total_ms=int(wall * 1000),
            routes_ok=None,
            routes_failed=None,
            vias=None,
            drc_shorts=None,
            drc_unconnected=None,
            stages=None,
            error=f"exit {proc.returncode} — see {stderr_out}",
        )

    if not json_out.exists():
        return RunResult(
            combo=combo,
            json_path=json_out,
            success=False,
            score=None,
            total_ms=int(wall * 1000),
            routes_ok=None,
            routes_failed=None,
            vias=None,
            drc_shorts=None,
            drc_unconnected=None,
            stages=None,
            error="no JSON produced",
        )

    res = parse_result_json(combo, json_out)
    print(
        f"[ok]   {combo.label()}: score={res.score} time={res.total_ms / 1000:.1f}s"
        f" routes={res.routes_ok}/{(res.routes_ok or 0) + (res.routes_failed or 0)}"
        f" drc={res.drc_shorts}S/{res.drc_unconnected}U"
    )
    return res


def write_summary(name: str, sha: str, spec: dict[str, Any], runs: list[RunResult]) -> Path:
    BENCH_DIR.mkdir(parents=True, exist_ok=True)
    ts = int(time.time())
    out_path = BENCH_DIR / f"sweep-{name}-{ts}.json"

    rows = []
    for r in runs:
        rows.append(
            {
                "combo": {
                    "seed": r.combo.seed,
                    "rounds": r.combo.rounds,
                    "max_iters": r.combo.max_iters,
                    "env": r.combo.env,
                    "label": r.combo.label(),
                },
                "score": r.score,
                "total_ms": r.total_ms,
                "routes_ok": r.routes_ok,
                "routes_failed": r.routes_failed,
                "vias": r.vias,
                "drc": (
                    None
                    if r.drc_shorts is None
                    else {"shorts": r.drc_shorts, "unconnected": r.drc_unconnected}
                ),
                "stages": r.stages,
                "skipped": r.skipped,
                "success": r.success,
                "error": r.error,
                "json_path": str(r.json_path.relative_to(REPO_ROOT))
                if r.json_path.is_relative_to(REPO_ROOT)
                else str(r.json_path),
            }
        )

    summary = {
        "name": name,
        "git_sha": sha,
        "generated_at": ts,
        "spec": spec,
        "runs": rows,
    }
    out_path.write_text(json.dumps(summary, indent=2) + "\n")
    print(f"\nwrote {out_path.relative_to(REPO_ROOT)}")
    return out_path


def print_table(runs: list[RunResult]) -> None:
    successful = [r for r in runs if r.success and r.score is not None]
    successful.sort(key=lambda r: (r.score, r.total_ms or 1e18))

    print("\n=== Ranked results ===")
    print(
        f"{'rank':>4}  {'label':<28}  {'score':>6}  {'time(s)':>7}  "
        f"{'routes':>9}  {'vias':>4}  {'drc':>9}  {'stages place/route/drc(s)':<28}"
    )
    for i, r in enumerate(successful, start=1):
        rk = f"{i}."
        if r.skipped:
            rk = f"{i}*"  # skipped/cached
        time_s = (r.total_ms or 0) / 1000
        routes = f"{r.routes_ok}/{(r.routes_ok or 0) + (r.routes_failed or 0)}"
        drc = f"{r.drc_shorts}S/{r.drc_unconnected}U" if r.drc_shorts is not None else "—"
        st = r.stages or {}
        stages_s = (
            f"{st.get('placement_ms', 0) / 1000:5.1f}/"
            f"{st.get('routing_ms', 0) / 1000:5.1f}/"
            f"{st.get('drc_ms', 0) / 1000:5.1f}"
            if r.stages
            else "—"
        )
        print(
            f"{rk:>4}  {r.combo.label():<28}  {r.score:6.2f}  {time_s:7.1f}  "
            f"{routes:>9}  {r.vias:>4}  {drc:>9}  {stages_s:<28}"
        )

    failures = [r for r in runs if not r.success]
    if failures:
        print("\n=== Failures ===")
        for r in failures:
            print(f"  {r.combo.label()}: {r.error}")


def ensure_pipeline_built() -> None:
    if PIPELINE_BIN.exists():
        return
    print("pipeline binary missing — building (cargo build -p pcb-pipeline --release)...")
    subprocess.check_call(
        ["cargo", "build", "-p", "pcb-pipeline", "--release"], cwd=REPO_ROOT
    )


def main() -> None:
    ap = argparse.ArgumentParser(
        description="Hyperparameter sweep harness for the kvm-board pipeline."
    )
    ap.add_argument("-c", "--config", type=Path, help="YAML/TOML/JSON sweep spec")
    ap.add_argument("--name", default=None, help="Sweep name (used for summary filename)")
    ap.add_argument("--seeds", type=str, default=None, help="Comma-separated seeds (CLI mode)")
    ap.add_argument("--rounds", type=str, default=None, help="Comma-separated rounds")
    ap.add_argument("--max-iters", type=str, default=None, help="Comma-separated max_iters")
    ap.add_argument("-j", "--jobs", type=int, default=1, help="Parallel jobs (default 1)")
    ap.add_argument("--force", action="store_true", help="Re-run even if cached result exists")
    ap.add_argument("--dry-run", action="store_true", help="Print commands, do not run")
    ap.add_argument(
        "--no-stage-timing", action="store_true", help="Disable --stage-timing flag"
    )
    args = ap.parse_args()

    if args.config:
        spec = load_spec(args.config)
        sweep_name = args.name or args.config.stem
    else:
        spec = {}
        if args.seeds:
            spec["seeds"] = [int(x) for x in args.seeds.split(",") if x.strip()]
        if args.rounds:
            spec["rounds"] = [int(x) for x in args.rounds.split(",") if x.strip()]
        if args.max_iters:
            spec["max_iters"] = [int(x) for x in args.max_iters.split(",") if x.strip()]
        sweep_name = args.name or "cli"

    if args.no_stage_timing:
        spec["stage_timing"] = False

    combos = expand_combos(spec)
    if not combos:
        print("no combinations to run", file=sys.stderr)
        sys.exit(1)

    sha = git_sha()
    ensure_pipeline_built()

    print(f"sweep name : {sweep_name}")
    print(f"git sha    : {sha}")
    print(f"combinations: {len(combos)}")
    print(f"jobs       : {args.jobs}")
    print(f"design     : {DESIGN_TOML.relative_to(REPO_ROOT)}")
    print()

    runs: list[RunResult] = []
    if args.jobs <= 1:
        for c in combos:
            runs.append(run_one(c, sha, args.force, args.dry_run))
    else:
        with cf.ThreadPoolExecutor(max_workers=args.jobs) as ex:
            futures = [
                ex.submit(run_one, c, sha, args.force, args.dry_run) for c in combos
            ]
            for f in cf.as_completed(futures):
                runs.append(f.result())

    runs.sort(key=lambda r: (r.combo.seed, r.combo.rounds, r.combo.max_iters))

    if not args.dry_run:
        write_summary(sweep_name, sha, spec, runs)

    print_table(runs)


if __name__ == "__main__":
    main()
