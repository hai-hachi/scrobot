"""Nav2 Integration Lab configuration and paired-run scorecard.

This module deliberately does not start a Gazebo or Nav2 stack. Planning-only
and tracking-only stacks cannot be combined by calling both start endpoints:
the physical integration runner is a separate phase of work.
"""
from copy import deepcopy
from pathlib import Path
from threading import RLock
import json
import math
import os
import tempfile

import yaml

from planning.scene import validate_scene
from tracking.core import CONTROLLERS

ROOT = Path(__file__).resolve().parents[3]
SETTINGS = ROOT / "tools/configs/labs/nav2_integration.yaml"
RESULTS = ROOT / "evaluation_results/nav2_lab/integration"
PLANNERS = ("NavFnAStar", "SmacLattice", "ThetaStar")
CASES = ("empty", "static", "dynamic")
SMC = tuple(c for c in CONTROLLERS if c.startswith("SMC_"))
METRICS = (
    "crosstrack_rmse_m", "crosstrack_ise_m2s",
    "heading_rmse_rad", "heading_ise_rad2s",
    "distance_m", "completion_s", "replans",
    "final_position_m", "final_heading_rad",
)
DEFAULT = {
    "start": {"x": 0.0, "y": 0.0, "yaw_deg": 0.0},
    "goal": {"x": -2.0, "y": 0.0, "yaw_deg": 0.0},
    "cases": {"empty": [], "static": [], "dynamic": []},
    "controller_b": "SMC_EX_2ND",
    "disturbance": {
        "enabled": False, "delay_s": 3.0, "duration_s": 0.5,
        "force_n": 5.0, "direction_deg": 90.0, "torque_nm": 0.0,
    },
}


def finite_number(value, name, minimum, maximum):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(name + " must be numeric")
    if not math.isfinite(value) or not minimum <= value <= maximum:
        raise ValueError(name + " outside valid range")
    return float(value)


def pose(value, name):
    if not isinstance(value, dict) or set(value) != {"x", "y", "yaw_deg"}:
        raise ValueError(name + " must have x, y, yaw_deg")
    return {
        "x": finite_number(value["x"], name+".x", -8.5, 8.5),
        "y": finite_number(value["y"], name+".y", -4.5, 4.5),
        "yaw_deg": finite_number(value["yaw_deg"], name+".yaw_deg", -180, 180),
    }


def validate_settings(value):
    if not isinstance(value, dict) or set(value) != set(DEFAULT):
        raise ValueError("Integration settings fields do not match schema")
    start = pose(value["start"], "start")
    goal = pose(value["goal"], "goal")
    if math.hypot(start["x"]-goal["x"], start["y"]-goal["y"]) < 0.2:
        raise ValueError("Goal must differ from start by at least 0.2 m")
    cases = value["cases"]
    if not isinstance(cases, dict) or set(cases) != set(CASES):
        raise ValueError("Expected empty, static and dynamic environments")
    checked = {}
    for name in CASES:
        items = cases[name]
        scene = validate_scene({"robot": start, "obstacles": items})
        if name == "empty" and scene["obstacles"]:
            raise ValueError("Empty case must not have obstacles")
        if name == "static" and any(x["kind"] != "box" for x in scene["obstacles"]):
            raise ValueError("Static case must contain cubes only")
        checked[name] = scene["obstacles"]
    controller = value["controller_b"]
    if controller not in SMC:
        raise ValueError("Controller B must be an SMC from Tracker Lab")
    d = value["disturbance"]
    if not isinstance(d, dict) or set(d) != set(DEFAULT["disturbance"]):
        raise ValueError("Disturbance fields do not match schema")
    if not isinstance(d["enabled"], bool):
        raise ValueError("Disturbance enabled must be Boolean")
    disturbance = {
        "enabled": d["enabled"],
        "delay_s": finite_number(d["delay_s"], "delay_s", 0, 120),
        "duration_s": finite_number(d["duration_s"], "duration_s", 0.05, 10),
        "force_n": finite_number(d["force_n"], "force_n", 0, 200),
        "direction_deg": finite_number(d["direction_deg"], "direction_deg", -180, 180),
        "torque_nm": finite_number(d["torque_nm"], "torque_nm", -50, 50),
    }
    return {"start": start, "goal": goal, "cases": checked,
            "controller_b": controller, "disturbance": disturbance}


def scorecard(rows):
    """Pair only matching planner/case/run keys. Lower metrics win.

    Do not compare a successful controller against a failed/unfinished one,
    or silently equate data measured against different reference paths.
    """
    table = {}
    totals = {"RPP": 0, "SMC": 0}
    for row in rows:
        if (not isinstance(row, dict) or row.get("planner") not in PLANNERS
                or row.get("case") not in CASES
                or row.get("controller") not in ("RPP", "SMC")
                or not isinstance(row.get("run_key"), str)
                or not row["run_key"] or len(row["run_key"]) > 80):
            continue
        key = (row["case"], row["planner"], row["run_key"])
        table.setdefault(key, {})[row["controller"]] = row
    groups = []
    for (case, planner, run_key), pair in sorted(table.items()):
        wins = {"RPP": [], "SMC": []}
        a, b = pair.get("RPP"), pair.get("SMC")
        if a and b and a.get("status") == b.get("status") == "success":
            for metric in METRICS:
                av, bv = a.get(metric), b.get(metric)
                if any(isinstance(v, bool) or not isinstance(v, (int, float))
                       or not math.isfinite(v) or v < 0 for v in (av, bv)):
                    continue
                if abs(av-bv) <= max(1e-9, 1e-6*max(av, bv)):
                    continue
                winner = "RPP" if av < bv else "SMC"
                wins[winner].append(metric)
                totals[winner] += 1
        groups.append({"case":case, "planner":planner, "run_key":run_key,
                       "runs":pair, "wins":wins})
    return {"groups": groups, "total_wins": totals, "metrics": METRICS}


class IntegrationService:
    def __init__(self, settings_path=SETTINGS, results_path=RESULTS):
        self.path = Path(settings_path)
        self.results_path = Path(results_path)
        self.lock = RLock()

    def config(self):
        with self.lock:
            if not self.path.exists():
                return {"settings": deepcopy(DEFAULT), "saved": False}
            data = yaml.safe_load(self.path.read_text(encoding="utf-8"))
            if (not isinstance(data, dict) or data.get("lab") != "nav2_integration"
                    or data.get("schema_version") != 1):
                raise ValueError("Invalid integration YAML")
            return {"settings": validate_settings(data.get("settings")), "saved": True}

    def save(self, value):
        checked = validate_settings(value)
        with self.lock:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            doc = {"schema_version":1, "lab":"nav2_integration", "settings":checked}
            with tempfile.NamedTemporaryFile("w", dir=self.path.parent,
                    prefix=".nav2_integration_", suffix=".tmp",
                    delete=False, encoding="utf-8") as handle:
                tmp = Path(handle.name)
                yaml.safe_dump(doc, handle, sort_keys=False)
                handle.flush()
                os.fsync(handle.fileno())
            try:
                os.replace(tmp, self.path)
            finally:
                tmp.unlink(missing_ok=True)
        return {"settings": checked, "saved": True}

    def results(self):
        # Runs will be produced by a dedicated physical integration runner.
        # Missing results are intentionally represented as missing, not zeros.
        rows = []
        if self.results_path.exists():
            for file in sorted(self.results_path.glob("*.json"))[:500]:
                if file.is_symlink() or file.stat().st_size > 200_000:
                    continue
                try:
                    record = json.loads(file.read_text(encoding="utf-8"))
                    if isinstance(record, dict):
                        rows.append(record)
                except (ValueError, UnicodeError, OSError):
                    continue
        return scorecard(rows)
