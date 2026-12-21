"""Environment helpers for SCROBOT lab child processes."""
from __future__ import annotations

import os
from pathlib import Path


def lab_python_environment(repo_root: Path) -> dict[str, str]:
    """Return an environment that can import package-style lab modules.

    Running ``python tools/labs/<lab>/server.py`` puts the server directory,
    rather than its parent, at the front of sys.path. Servers that import
    ``lighting_lab.backend`` (and similar packages) therefore need
    ``tools/labs`` on PYTHONPATH. Keep the repository root too for imports
    using the ``tools.labs`` namespace, and preserve ROS/workspace paths.
    """
    root = Path(repo_root).resolve()
    required = [str(root / "tools" / "labs"), str(root)]
    existing = [
        item for item in os.environ.get("PYTHONPATH", "").split(os.pathsep)
        if item
    ]
    merged: list[str] = []
    for item in required + existing:
        if item not in merged:
            merged.append(item)
    env = os.environ.copy()
    env["PYTHONPATH"] = os.pathsep.join(merged)
    return env
