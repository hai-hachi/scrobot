"""Case A pure logic: validated settings, repeatable court poses and metrics.

No ROS imports, allowing offline testing and result inspection.
"""
from __future__ import annotations

import hashlib
import json
import math
import random
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "tools/configs/labs/full_run_case_a.yaml"
RESULTS = ROOT / "evaluation_results/full_run_lab"
COURT_X = 6.70
COURT_Y = 3.05
SAFE_X = 6.05
SAFE_Y = 2.40

DEFAULT = {
    "schema_version": 1,
    "lab": "full_run_case_a",
    "settings": {
        "spawn_mode": "random",
        "search_strategy": "rotate",
        "count": 10,
        "seed": 20261215,
        "fixed_pose": {"x": 2.0, "y": 1.0, "yaw_deg": 90.0},
        "xy_tolerance_m": 0.10,
        "yaw_tolerance_deg": 10.0,
        "stable_sec": 1.0,
        "timeout_sim_sec": 60.0,
        "sample_count": 15,
        "search_omega": 0.35,
        "maintenance_sec": 0.0,
        "rtf": 0.25,
    },
}

PROVENANCE = [
    "tools/configs/labs/lighting_lab.yaml",
    "tools/configs/labs/camera_lab.yaml",
    "tools/configs/labs/apriltags_lab.yaml",
    "tools/configs/labs/mobility_lab.yaml",
    "tools/configs/labs/odometry_lab.yaml",
    "tools/configs/labs/performance_lab.yaml",
    "src/scrobot_simulation/config/mobility_calibration.yaml",
    "src/scrobot_simulation/config/odometry_calibration.yaml",
    "src/scrobot_simulation/config/lighting_lab.yaml",
    "src/scrobot_simulation/worlds/badminton_court.sdf",
    "src/scrobot_localization/config/court_landmarks.yaml",
    "src/scrobot_localization/config/ekf.yaml",
    "src/scrobot_perception/config/perception.yaml",
    "src/scrobot_control/config/command_pipeline.yaml",
]


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def validate(raw):
    """Reject ambiguous, nonfinite and unsafe test configurations."""
    if not isinstance(raw, dict):
        raise ValueError("settings must be an object")
    s = dict(DEFAULT["settings"])
    s.update(raw)
    if s["spawn_mode"] not in {"random", "grid", "fixed"}:
        raise ValueError("invalid spawn_mode")
    if s["search_strategy"] not in {"stationary", "rotate", "approach"}:
        raise ValueError("invalid search_strategy")
    for name, low, high in (
        ("count", 1, 200), ("seed", 0, 2147483647),
        ("xy_tolerance_m", 0.01, 0.50),
        ("yaw_tolerance_deg", 1, 30),
        ("stable_sec", 0.2, 10),
        ("timeout_sim_sec", 10, 300),
        ("sample_count", 3, 50),
        ("search_omega", 0.05, 0.60),
        ("maintenance_sec", 0, 120),
        ("rtf", 0.05, 1),
    ):
        val = s.get(name)
        if isinstance(val, bool) or not isinstance(val, (float, int)):
            raise ValueError(name + " must be numeric")
        if not math.isfinite(val) or not low <= val <= high:
            raise ValueError(name + " out of range")
        if name in {"count", "seed", "sample_count"} and int(val) != val:
            raise ValueError(name + " must be an integer")
    pose = s.get("fixed_pose")
    if not isinstance(pose, dict):
        raise ValueError("fixed_pose must be an object")
    for key, limit in (("x", SAFE_X), ("y", SAFE_Y), ("yaw_deg", 180)):
        val = pose.get(key)
        if isinstance(val, bool) or not isinstance(val, (float, int)):
            raise ValueError("fixed_pose." + key + " must be numeric")
        if not math.isfinite(val) or abs(val) > limit:
            raise ValueError("fixed_pose." + key + " outside allowed court pose")
    s["count"] = int(s["count"])
    s["seed"] = int(s["seed"])
    s["sample_count"] = int(s["sample_count"])
    s["fixed_pose"] = {k: float(pose[k]) for k in ("x", "y", "yaw_deg")}
    return s


def scenarios(settings):
    """Produce reproducible poses; grid yaw is also seeded, not always north."""
    s = validate(settings)
    rng = random.Random(s["seed"])
    output = []
    n = s["count"]
    if s["spawn_mode"] == "grid":
        nx = math.ceil(math.sqrt(n * SAFE_X / SAFE_Y))
        ny = math.ceil(n / nx)
        points = [
            (-SAFE_X + (2 * SAFE_X) * (i + 0.5) / nx,
             -SAFE_Y + (2 * SAFE_Y) * (j + 0.5) / ny)
            for j in range(ny) for i in range(nx)
        ][:n]
    else:
        points = [
            (rng.uniform(-SAFE_X, SAFE_X), rng.uniform(-SAFE_Y, SAFE_Y))
            for _ in range(n)
        ]
    for i in range(n):
        x, y = (s["fixed_pose"]["x"], s["fixed_pose"]["y"]) if s["spawn_mode"] == "fixed" else points[i]
        yaw = s["fixed_pose"]["yaw_deg"] if s["spawn_mode"] == "fixed" else rng.uniform(-180, 180)
        output.append({
            "index": i + 1, "seed": s["seed"], "x": round(x, 5),
            "y": round(y, 5), "yaw_deg": round(yaw, 5),
        })
    return output


def snapshot_files():
    out = {}
    for rel in PROVENANCE:
        p = ROOT / rel
        if p.is_file():
            b = p.read_bytes()
            out[rel] = {"sha256": hashlib.sha256(b).hexdigest(), "bytes": len(b)}
        else:
            out[rel] = {"missing": True}
    return out


def time_weighted_metrics(samples):
    """Error metrics only after a committed global correction, not prior drift."""
    usable = [
        x for x in samples if x.get("localized") and
        isinstance(x.get("xy_error"), (float, int)) and
        isinstance(x.get("yaw_error_rad"), (float, int))
    ]
    if len(usable) < 2:
        return {"duration_sim_sec": 0, "xy_rmse_m": None,
                "xy_ise_m2s": None, "yaw_rmse_deg": None,
                "yaw_ise_rad2s": None}
    xy_ise = yaw_ise = duration = 0.0
    for a, b in zip(usable, usable[1:]):
        dt = b["t"] - a["t"]
        if not 0 < dt <= 2:
            continue
        xy_ise += dt * (a["xy_error"] ** 2 + b["xy_error"] ** 2) / 2
        yaw_ise += dt * (a["yaw_error_rad"] ** 2 + b["yaw_error_rad"] ** 2) / 2
        duration += dt
    return {
        "duration_sim_sec": round(duration, 4),
        "xy_rmse_m": math.sqrt(xy_ise / duration) if duration else None,
        "xy_ise_m2s": xy_ise if duration else None,
        "yaw_rmse_deg": math.degrees(math.sqrt(yaw_ise / duration)) if duration else None,
        "yaw_ise_rad2s": yaw_ise if duration else None,
    }


def atomic_json(path, payload):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(path.suffix + ".tmp")
    temp.write_text(json.dumps(payload, allow_nan=False, indent=2), encoding="utf-8")
    temp.replace(path)
