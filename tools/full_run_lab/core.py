"""Case A pure logic: validated settings, repeatable court poses and metrics.

No ROS imports, allowing offline testing and result inspection.
"""
from __future__ import annotations

import hashlib
import json
import math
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
        "presets": [
            {"id": "a", "name": "A · Near left baseline", "x": -5.1, "y": 1.3, "yaw_deg": 0.0, "enabled": True},
            {"id": "b", "name": "B · Center left", "x": -2.2, "y": -1.2, "yaw_deg": 115.0, "enabled": True},
            {"id": "c", "name": "C · Right baseline", "x": 5.1, "y": -1.2, "yaw_deg": 180.0, "enabled": True},
            {"id": "d", "name": "D · Center right", "x": 2.1, "y": 1.3, "yaw_deg": -90.0, "enabled": True},
        ],
        "selected_preset": "a",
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
    """Validate explicit selectable court poses and the localization criteria.

    Legacy generated seeds/counts are intentionally ignored; the user owns the
    starting positions. The active set is the source of truth for a batch.
    """
    if not isinstance(raw, dict):
        raise ValueError("settings must be an object")
    defaults = DEFAULT["settings"]
    s = {k: raw.get(k, value) for k, value in defaults.items()}
    for name, low, high in (
        ("xy_tolerance_m", 0.01, 0.50),
        ("yaw_tolerance_deg", 1, 30),
        ("stable_sec", 0.2, 10),
        ("timeout_sim_sec", 10, 300),
        ("sample_count", 3, 50),
        ("search_omega", 0.05, 0.60),
        ("maintenance_sec", 0, 120),
        ("rtf", 0.05, 1),
    ):
        value = s[name]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(name + " must be numeric")
        if not math.isfinite(value) or not low <= value <= high:
            raise ValueError(name + " out of range")
    if int(s["sample_count"]) != s["sample_count"]:
        raise ValueError("sample_count must be an integer")
    s["sample_count"] = int(s["sample_count"])

    poses = s["presets"]
    if not isinstance(poses, list) or not 1 <= len(poses) <= 100:
        raise ValueError("Presets must contain 1 to 100 poses")
    seen = set()
    validated = []
    for i, pose in enumerate(poses):
        if not isinstance(pose, dict):
            raise ValueError("Each preset must be an object")
        pid = pose.get("id")
        if not isinstance(pid, str) or not pid or len(pid) > 40 or not pid.replace("_", "").replace("-", "").isalnum() or pid in seen:
            raise ValueError("Preset IDs must be unique and alphanumeric")
        seen.add(pid)
        label = pose.get("name")
        if not isinstance(label, str) or not 1 <= len(label.strip()) <= 64:
            raise ValueError("Preset requires a name (max 64 characters)")
        if type(pose.get("enabled")) is not bool:
            raise ValueError("Preset enabled must be a checkbox value")
        coords = {}
        for field, limit in (("x", SAFE_X), ("y", SAFE_Y), ("yaw_deg", 180)):
            value = pose.get(field)
            if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value) or abs(value) > limit:
                raise ValueError(f"Preset {pid}: {field} must be inside the allowed court pose")
            coords[field] = float(value)
        validated.append({"id": pid, "name": label.strip(), **coords, "enabled": pose["enabled"]})
    s["presets"] = validated
    if s["selected_preset"] not in seen:
        raise ValueError("Selected preset must exist")
    return s


def scenarios(settings):
    """Exactly the checked presets, in user-defined order; no random spawning."""
    s = validate(settings)
    return [
        {"index": i + 1, "preset_id": p["id"], "name": p["name"],
         "x": p["x"], "y": p["y"], "yaw_deg": p["yaw_deg"]}
        for i, p in enumerate(s["presets"]) if p["enabled"]
    ]


def single_scenario(settings):
    """Selected preset can be tested even if its batch checkbox is off."""
    s = validate(settings)
    p = next(p for p in s["presets"] if p["id"] == s["selected_preset"])
    return {"index": s["presets"].index(p) + 1, "preset_id": p["id"],
            "name": p["name"], "x": p["x"], "y": p["y"], "yaw_deg": p["yaw_deg"]}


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
