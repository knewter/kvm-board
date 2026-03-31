"""Pipeline progress reporter — writes status to JSON for the dev server.

Usage:
    from pipeline_progress import PipelineProgress

    progress = PipelineProgress()
    progress.start_step("BGA fanout")
    progress.complete_step("BGA fanout", {"tracks": 83, "vias": 25})
    progress.render_available("routed-3d.png")
    progress.save()
"""
from __future__ import annotations

import json
import os
import time
from typing import Optional


_PROGRESS_PATH = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    "site", "public", "pcb", "pipeline-progress.json"
)


class PipelineProgress:
    def __init__(self, path: str = _PROGRESS_PATH, reset: bool = False):
        self.path = path
        os.makedirs(os.path.dirname(path), exist_ok=True)
        # Load existing progress (append mode) unless reset requested
        if not reset and os.path.exists(path):
            try:
                with open(path) as f:
                    self.data = json.load(f)
                self.data["status"] = "running"
            except (json.JSONDecodeError, KeyError):
                self.data = self._fresh()
        else:
            self.data = self._fresh()
        self.save()

    @staticmethod
    def _fresh():
        return {
            "started_at": time.time(),
            "status": "running",
            "steps": [],
            "renders": [],
            "drc": None,
            "shorts": None,
            "unconnected": None,
        }

    def start_step(self, name: str, tool: str = ""):
        self.data["steps"].append({
            "name": name,
            "tool": tool,
            "status": "running",
            "started_at": time.time(),
            "completed_at": None,
            "details": {},
        })
        self.save()

    def complete_step(self, name: str, details: Optional[dict] = None):
        for step in self.data["steps"]:
            if step["name"] == name and step["status"] == "running":
                step["status"] = "done"
                step["completed_at"] = time.time()
                if details:
                    step["details"].update(details)
                break
        self.save()

    def update_step_details(self, name: str, details: dict):
        """Update details on the currently running (or last matching) step."""
        for step in reversed(self.data["steps"]):
            if step["name"] == name:
                step["details"].update(details)
                break
        self.save()

    def set_stats(self, **kwargs):
        """Set top-level stats (components_placed, traces_routed, etc.)."""
        self.data.setdefault("stats", {}).update(kwargs)
        self.save()

    def fail_step(self, name: str, error: str = ""):
        for step in self.data["steps"]:
            if step["name"] == name and step["status"] == "running":
                step["status"] = "failed"
                step["completed_at"] = time.time()
                step["details"]["error"] = error
                break
        self.save()

    def render_available(self, filename: str, step_name: str = ""):
        self.data["renders"].append({
            "filename": filename,
            "step": step_name,
            "timestamp": time.time(),
        })
        self.save()

    def set_drc(self, shorts: int, unconnected: int, violations: int):
        self.data["drc"] = {
            "shorts": shorts,
            "unconnected": unconnected,
            "violations": violations,
            "timestamp": time.time(),
        }
        self.data["shorts"] = shorts
        self.data["unconnected"] = unconnected
        self.save()

    def finish(self, status: str = "done"):
        self.data["status"] = status
        self.data["finished_at"] = time.time()
        self.save()

    def save(self):
        with open(self.path, "w") as f:
            json.dump(self.data, f, indent=2)
