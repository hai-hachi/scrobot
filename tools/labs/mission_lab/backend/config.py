"""Validated Mission Lab configuration, separate from production parameters."""
from __future__ import annotations
import math
from tools.labs.shared import lab_configs

LAB_KEY = "mission"
DEFAULTS = {
    "spawn": {"x": 2.0, "y": 3.05, "yaw": 3.14159},
    "localization": {"search_angular_speed": 0.35, "timeout_s": 60.0,
        "stable_duration_s": 1.0, "stable_samples": 15,
        "position_tolerance_m": 0.10, "heading_tolerance_deg": 10.0},
    "batch": {"trials": 1},
}

def validate(settings):
    if not isinstance(settings, dict) or set(settings) != set(DEFAULTS):
        raise ValueError("Mission Lab settings must contain spawn, localization and batch")
    spawn, loc, batch = settings["spawn"], settings["localization"], settings["batch"]
    if not all(isinstance(x, dict) for x in (spawn, loc, batch)):
        raise ValueError("Mission Lab setting groups must be mappings")
    if set(spawn) != {"x", "y", "yaw"} or set(loc) != {"search_angular_speed", "timeout_s", "stable_duration_s", "stable_samples", "position_tolerance_m", "heading_tolerance_deg"} or set(batch) != {"trials"}:
        raise ValueError("Unexpected Mission Lab configuration fields")
    bounds = {
        ("spawn", "x"): (-8.5, 8.5), ("spawn", "y"): (-4.5, 4.5), ("spawn", "yaw"): (-math.pi, math.pi),
        ("localization", "search_angular_speed"): (0.05, 1.5), ("localization", "timeout_s"): (5.0, 300.0),
        ("localization", "stable_duration_s"): (0.1, 10.0), ("localization", "position_tolerance_m"): (0.01, 0.5),
        ("localization", "heading_tolerance_deg"): (0.5, 45.0),
    }
    for (group, key), (low, high) in bounds.items():
        value = settings[group][key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f"{group}.{key} must be between {low} and {high}")
    for group, key, low, high in (("localization", "stable_samples", 1, 100), ("batch", "trials", 1, 100)):
        value = settings[group][key]
        if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= high:
            raise ValueError(f"{group}.{key} must be an integer from {low} to {high}")
    return settings

def load():
    saved = lab_configs.read(LAB_KEY)
    return validate(saved if saved is not None else DEFAULTS)

def save(settings):
    return lab_configs.save(LAB_KEY, validate(settings), validator=validate)
