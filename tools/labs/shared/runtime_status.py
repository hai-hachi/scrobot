"""Consistent runtime/readiness envelope for SCROBOT laboratory backends.

The envelope is additive: callers keep their existing lab-specific status keys
and attach this object under the runtime key. Process ownership and domain
checks remain with each lab; this module only normalizes their reported state.
"""
from __future__ import annotations

from datetime import datetime, timezone
from pathlib import Path
import time
from typing import Any, Mapping


def _started_at(value: Any) -> str | None:
    """Normalize epoch timestamps and ISO timestamps to an ISO UTC string."""
    if value is None:
        return None
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return datetime.fromtimestamp(float(value), timezone.utc).isoformat()
    return str(value)


def _normalize_check(value: Any) -> dict[str, Any]:
    if isinstance(value, Mapping):
        ready = value.get("ready")
        required = value.get("required", True)
        message = value.get("message")
    else:
        ready, required, message = value, True, None

    if ready is not None and not isinstance(ready, bool):
        raise TypeError("Readiness check 'ready' must be bool or None")
    if not isinstance(required, bool):
        raise TypeError("Readiness check 'required' must be a bool")
    if message is not None and not isinstance(message, str):
        raise TypeError("Readiness check 'message' must be a string or None")
    return {
        "state": "ready" if ready is True else "waiting" if ready is False else "unknown",
        "ready": ready,
        "required": required,
        "message": message,
    }


def runtime_status(
    process: Any = None,
    *,
    started_at: Any = None,
    started_monotonic: float | None = None,
    checks: Mapping[str, Any] | None = None,
    error: str | None = None,
    log_ref: str | Path | None = None,
    managed: bool = True,
    startup_timeout_s: float = 45.0,
    now_monotonic: float | None = None,
) -> dict[str, Any]:
    """Build a stable runtime envelope from a process and lab-owned probes.

    process must be a subprocess-like object exposing pid and poll(), or None.
    For attached/external simulations, pass managed=False and report external
    readiness through checks.

    Required checks gate readiness. Optional checks are exposed to clients but
    never hold the runtime in starting or degraded. A live process with no
    required probes is considered ready; domain-specific probes should be
    added when process liveness alone is insufficient.
    """
    if not isinstance(managed, bool):
        raise TypeError("managed must be a bool")
    if isinstance(startup_timeout_s, bool) or startup_timeout_s < 0:
        raise ValueError("startup_timeout_s must be non-negative")

    now = time.monotonic() if now_monotonic is None else float(now_monotonic)
    if started_monotonic is not None:
        elapsed = max(0.0, now - float(started_monotonic))
    elif isinstance(started_at, (int, float)) and not isinstance(started_at, bool):
        elapsed = max(0.0, time.time() - float(started_at))
    else:
        elapsed = None

    exit_code = process.poll() if process is not None else None
    process_alive = process is not None and exit_code is None
    normalized = {
        str(name): _normalize_check(value)
        for name, value in (checks or {}).items()
    }
    required = [item for item in normalized.values() if item["required"]]
    all_required_ready = (
        all(item["ready"] is True for item in required)
        if required else process is not None and exit_code is None
    )
    waiting_required = [
        item for item in required if item["ready"] is not True
    ]

    if process is not None and exit_code is not None:
        state = "failed" if exit_code != 0 else "stopped"
        readiness_state = "failed" if exit_code != 0 else "stopped"
    elif process is None and managed:
        state = readiness_state = "stopped"
    elif all_required_ready:
        state = readiness_state = "ready"
    else:
        timed_out = elapsed is not None and elapsed >= startup_timeout_s
        state = readiness_state = "degraded" if timed_out else "starting"

    messages = [
        item["message"] for item in waiting_required
        if item.get("message")
    ]
    readiness_message = messages[0] if messages else None
    if not readiness_message and state == "starting":
        readiness_message = "Waiting for required runtime checks."
    elif not readiness_message and state == "degraded":
        readiness_message = "Required runtime checks did not become ready before the startup timeout."

    process_info = {
        "pid": getattr(process, "pid", None) if process is not None else None,
        "alive": process_alive if process is not None else None,
        "exit_code": exit_code,
        "managed": managed,
    }
    return {
        "state": state,
        "started_at": _started_at(started_at),
        "elapsed_s": round(elapsed, 1) if elapsed is not None else None,
        "process": process_info,
        "readiness": {
            "state": readiness_state,
            "checks": normalized,
            "message": readiness_message,
        },
        "error": error or None,
        "log_ref": str(log_ref) if log_ref is not None else None,
    }
