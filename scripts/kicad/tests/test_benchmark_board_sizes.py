# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for shrink benchmark result classification."""

from pathlib import Path

from benchmark_board_sizes import (
    best_pipeline_round,
    classify_failures,
    default_output_for_design,
    design_workspace_path,
    extract_routing_metrics,
    pipeline_failure_classification,
    plane_nets_from_design,
)


def test_classify_failures_uses_generic_drc_and_log_markers(tmp_path: Path) -> None:
    log = tmp_path / "run.log"
    log.write_text(
        """
  legalize_greedy: 1 overlaps remain after sort-and-place
    Legalization incomplete: 1 remaining overlaps
  Diff pairs: 0 twins accepted, 7 fell back to A*
  BGA fanout pre-pass: 18 escapes emitted (of 20 BGA nets), 0 stacked microvias emitted
  power_vias: 12 in-pad, 3 escape-then-plane, 2 radial (5 stubs), 4 failed
  via-sweep[pre-pv]: dropped 9 vias (incl. 0 stack members)
    Failed: NET_A, NET_B, NET_C
""".strip()
    )
    drc = {
        "violations": 10,
        "unconnected": 3,
        "types": {
            "shorting_items": 2,
            "tracks_crossing": 1,
            "track_dangling": 2,
            "holes_co_located": 1,
            "silk_overlap": 1,
        },
    }

    result = classify_failures(drc, log)
    categories = result["categories"]

    assert categories["via_track_conflict"]["count"] == 9
    assert categories["pair_routing_fallback"]["count"] == 7
    assert categories["plane_access"]["count"] == 4
    assert categories["connectivity"]["count"] == 3
    assert categories["detailed_routing_conflict"]["count"] == 3
    assert categories["router_failed_nets"]["count"] == 3
    assert categories["dangling_geometry"]["count"] == 2
    assert categories["dense_package_escape"]["count"] == 2
    assert categories["placement_legalization"]["count"] == 2
    assert categories["via_geometry"]["count"] == 1
    assert categories["cosmetic_cleanup"]["count"] == 1
    assert result["primary"] == "via_track_conflict"

    metrics = extract_routing_metrics(log)
    assert metrics["diff_pairs"] == {
        "twins_accepted": 0,
        "fallbacks": 7,
        "coupling_biased_branches": 0,
    }
    assert metrics["dense_package_escape"] == {"emitted": 18, "expected": 20, "missing": 2}
    assert metrics["plane_access"] == {
        "in_pad": 12,
        "escape_then_plane": 3,
        "radial": 2,
        "failed": 4,
    }


def test_classify_failures_detects_plane_backed_connectivity_from_design(tmp_path: Path) -> None:
    design = tmp_path / "design.toml"
    design.write_text(
        """
[board]
stackup = ["F.Cu", "In1.Cu:GND", "In2.Cu:+1V2", "B.Cu"]
""".strip()
    )
    drc_json = tmp_path / "drc.json"
    drc_json.write_text(
        """
{
  "unconnected_items": [
    {"items": [
      {"description": "Pad 1 [+1V2] of U1 on F.Cu"},
      {"description": "Track [+1V2] on In1.Cu"}
    ]},
    {"items": [
      {"description": "Pad 1 [SIGNAL] of U1 on F.Cu"},
      {"description": "Track [SIGNAL] on B.Cu"}
    ]}
  ],
  "violations": [
    {"type": "shorting_items", "items": [
      {"description": "Track [GND] on F.Cu"},
      {"description": "Track [SIGNAL] on F.Cu"}
    ]}
  ]
}
""".strip()
    )

    result = classify_failures(
        {"violations": 1, "unconnected": 2, "types": {"shorting_items": 1}},
        tmp_path / "missing.log",
        drc_json_path=drc_json,
        design_path=design,
    )

    assert plane_nets_from_design(design) == {"GND", "+1V2"}
    assert result["categories"]["plane_access"]["count"] == 2


def test_pipeline_failure_classification() -> None:
    result = pipeline_failure_classification("fast_loop exited with 2")

    assert result["primary"] == "pipeline_execution"
    assert result["categories"]["pipeline_execution"]["count"] == 1
    assert result["categories"]["pipeline_execution"]["reasons"] == ["fast_loop exited with 2"]


def test_workspace_paths_preserve_subproject_design_layout(tmp_path: Path) -> None:
    repo_hardware = Path(__file__).resolve().parents[3] / "hardware"
    base_design = repo_hardware / "design" / "door-sec" / "main.toml"
    case_dir = tmp_path / "case"

    design = design_workspace_path(base_design, case_dir)

    assert design == case_dir / "hardware" / "design" / "door-sec" / "main.toml"
    assert default_output_for_design(design) == (
        case_dir / "hardware" / "design" / "door-sec" / "door-sec.kicad_pcb"
    )


def test_best_pipeline_round_reads_rust_summary(tmp_path: Path) -> None:
    summary = tmp_path / "pipeline-summary.json"
    summary.write_text(
        """
{
  "best_round": 1,
  "best_score": 0.0,
  "total_ms": 1234,
  "rounds": [
    {"round": 0, "routes_ok": 5, "routes_failed": 1, "vias": 3, "score": 2.0, "drc": {"shorts": 0, "unconnected": 2}},
    {"round": 1, "routes_ok": 7, "routes_failed": 0, "vias": 4, "score": 0.0, "drc": {"shorts": 0, "unconnected": 0}}
  ]
}
""".strip()
    )

    assert best_pipeline_round(summary) == {
        "best_round": 1,
        "best_score": 0.0,
        "total_ms": 1234,
        "drc": {"shorts": 0, "unconnected": 0},
        "routes_ok": 7,
        "routes_failed": 0,
        "vias": 4,
    }


def test_extract_routing_metrics_reads_per_round_router_logs(tmp_path: Path) -> None:
    log = tmp_path / "run.log"
    log.write_text("fast_loop wrapper log without router stderr\n")
    state = tmp_path / "state"
    state.mkdir()
    (state / "round-0-router-stderr.log").write_text(
        """
  BGA fanout pre-pass: 29 escapes emitted (of 30 BGA nets), 0 stacked microvias emitted
  pathfinder pass 0: overuse_cells=724 drc_conflicts=109 routed=42 failed=2 score=20109
  pathfinder pass 4: overuse_cells=510 drc_conflicts=9 routed=30 failed=14 score=149
  ordering attempt 0: 86 routed, 14 failed, score 140149
  ripup TOTAL: 8 recovered across 6 iters, 6 still failed
  Diff pairs: 0 twins accepted, 7 fell back to A*, 1 coupling-biased branches
  power_vias: 85 in-pad, 2 escape-then-plane, 0 radial (88 stubs), 17 failed
""".strip()
    )

    metrics = extract_routing_metrics(log)

    assert metrics["diff_pairs"] == {
        "twins_accepted": 0,
        "fallbacks": 7,
        "coupling_biased_branches": 1,
    }
    assert metrics["dense_package_escape"] == {"emitted": 29, "expected": 30, "missing": 1}
    assert metrics["plane_access"]["failed"] == 17
    assert metrics["ordering_attempts"] == [
        {"attempt": 0, "routed": 86, "failed": 14, "score": 140149}
    ]
    assert metrics["pathfinder"]["best"] == {
        "pass": 4,
        "overuse_cells": 510,
        "drc_conflicts": 9,
        "routed": 30,
        "failed": 14,
        "score": 149,
    }
    assert metrics["ripup"] == [{"recovered": 8, "iterations": 6, "still_failed": 6}]
