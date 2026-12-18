"""Validated Mission Lab configuration, separate from production parameters."""
from __future__ import annotations

import copy
import math
import re

from tools.labs.shared import lab_configs

LAB_KEY = "mission"
POSE_NAME = re.compile(r"^[A-Z]{1,2}$")
DEFAULTS = {
    "spawn": {"x": 2.0, "y": 3.05, "yaw": 3.14159},
    "localization": {
        "search_angular_speed": 0.35,
        "timeout_s": 60.0,
        "stable_duration_s": 1.0,
        "stable_samples": 15,
        "position_tolerance_m": 0.10,
        "heading_tolerance_deg": 10.0,
    },
    "batch": {"trials": 1},
    "pose_presets": {},
}


def _number(value, name, low, high):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{name} must be between {low} and {high}")
    return float(value)


def validate(settings):
    if not isinstance(settings, dict):
        raise ValueError("Mission Lab settings must be a mapping")
    # Older saved Mission Lab YAML files predate named starting poses.
    candidate = copy.deepcopy(settings)
    candidate.setdefault("pose_presets", {})
    if set(candidate) != set(DEFAULTS):
        raise ValueError("Mission Lab settings must contain spawn, localization, batch and pose_presets")

    spawn = candidate["spawn"]
    loc = candidate["localization"]
    batch = candidate["batch"]
    presets = candidate["pose_presets"]
    if not all(isinstance(x, dict) for x in (spawn, loc, batch, presets)):
        raise ValueError("Mission Lab setting groups must be mappings")
    if set(spawn) != {"x", "y", "yaw"}:
        raise ValueError("Spawn requires x, y and yaw")
    if set(loc) != {
        "search_angular_speed", "timeout_s", "stable_duration_s",
        "stable_samples", "position_tolerance_m", "heading_tolerance_deg",
    }:
        raise ValueError("Unexpected localization configuration fields")
    if set(batch) != {"trials"}:
        raise ValueError("Batch requires trials")

    bounds = {
        ("spawn", "x"): (-8.5, 8.5),
        ("spawn", "y"): (-4.5, 4.5),
        ("spawn", "yaw"): (-math.pi, math.pi),
        ("localization", "search_angular_speed"): (0.05, 1.5),
        ("localization", "timeout_s"): (5.0, 300.0),
        ("localization", "stable_duration_s"): (0.1, 10.0),
        ("localization", "position_tolerance_m"): (0.01, 0.5),
        ("localization", "heading_tolerance_deg"): (0.5, 45.0),
    }
    for (group, key), (low, high) in bounds.items():
        _number(candidate[group][key], f"{group}.{key}", low, high)

    for group, key, low, high in (
        ("localization", "stable_samples", 1, 100),
        ("batch", "trials", 1, 100),
    ):
        value = candidate[group][key]
        if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= high:
            raise ValueError(f"{group}.{key} must be an integer from {low} to {high}")

    if len(presets) > 26:
        raise ValueError("Mission Lab supports up to 26 named starting poses")
    clean_presets = {}
    for name, pose in presets.items():
        if not isinstance(name, str) or not POSE_NAME.fullmatch(name):
            raise ValueError("Saved pose names must be uppercase letters (A–Z, AA–ZZ)")
        if not isinstance(pose, dict) or set(pose) != {"x", "y", "yaw_deg"}:
            raise ValueError(f"Pose {name} requires x, y and yaw_deg")
        clean_presets[name] = {
            "x": _number(pose["x"], f"pose_presets.{name}.x", -8.5, 8.5),
            "y": _number(pose["y"], f"pose_presets.{name}.y", -4.5, 4.5),
            "yaw_deg": _number(pose["yaw_deg"], f"pose_presets.{name}.yaw_deg", -180.0, 180.0),
        }

    candidate["pose_presets"] = clean_presets
    return candidate


def load():
    saved = lab_configs.read(LAB_KEY)
    return validate(saved if saved is not None else copy.deepcopy(DEFAULTS))


def save(settings):
    return lab_configs.save(LAB_KEY, validate(settings), validator=validate)


def next_pose_name(presets):
    """Return the first unused spreadsheet-style uppercase pose label."""
    for index in range(26):
        name = chr(ord("A") + index)
        if name not in presets:
            return name
    raise ValueError("All 26 Mission Lab pose slots are in use")
