"""RTF ownership adapter for the SCROBOT Lab Hub.

Most labs use the shared simulation_speed.yaml registry. Performance Lab is
different: its benchmark owns max_rtf in performance_lab.yaml. Never create a
second (unused) RTF value for it in simulation_speed.yaml.
"""
from __future__ import annotations

from tools.labs.shared.sim_speed import get as _get_shared, save as _save_shared
from tools.labs.shared.sim_speed import validate


def get(lab: str) -> float:
    if lab == "performance":
        from tools.labs.performance_lab.settings import read_settings
        return float(read_settings()["max_rtf"])
    return _get_shared(lab)


def save(lab: str, value: float) -> float:
    if lab != "performance":
        return _save_shared(lab, value)

    from tools.labs.performance_lab.settings import read_settings, save_settings
    cap = validate(value)
    settings = read_settings()
    if settings["max_rtf"] != cap:
        settings["max_rtf"] = cap
        save_settings(settings)
    return cap
