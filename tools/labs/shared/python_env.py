"""Environment bootstrap for SCROBOT lab child processes."""
from __future__ import annotations

import os
from pathlib import Path
from typing import Mapping


def lab_python_environment(
    repo_root: Path,
    *,
    base: Mapping[str, str] | None = None,
    overrides: Mapping[str, str | None] | None = None,
) -> dict[str, str]:
    """Build a child-process environment with the canonical lab import path.

    Preserve the caller's already-sourced ROS/workspace environment, prepend
    the repository's tools/labs and root import paths, then apply lab-owned
    overrides (for example ROS_DOMAIN_ID and GZ_PARTITION). Passing a base
    mapping makes the helper deterministic in tests and avoids mutating
    os.environ.
    """
    root = Path(repo_root).resolve()
    env = dict(os.environ if base is None else base)
    required = [str(root / "tools" / "labs"), str(root)]
    existing = [
        item for item in env.get("PYTHONPATH", "").split(os.pathsep)
        if item
    ]
    merged: list[str] = []
    for item in required + existing:
        if item not in merged:
            merged.append(item)
    env["PYTHONPATH"] = os.pathsep.join(merged)

    for key, value in (overrides or {}).items():
        if not isinstance(key, str) or not key:
            raise ValueError("Environment override names must be non-empty strings")
        if value is None:
            env.pop(key, None)
        elif isinstance(value, str):
            env[key] = value
        else:
            raise TypeError(f"Environment override {key!r} must be a string or None")
    return env
