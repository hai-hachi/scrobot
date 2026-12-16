"""Render standalone lab pages using canonical shared UI assets.

Keep checked-in snapshots for offline use and existing static checks.
HTTP responses refresh only the marked shared blocks, preserving order,
lab-specific scripts, CSS precedence, and all existing API routes.
"""
from pathlib import Path

from .sync_lab_theme import expected_for, INLINE, EXTERNAL, PERFORMANCE_HTML


def read_web_asset(path):
    path = Path(path).resolve()
    if path not in {candidate.resolve() for candidate in (*INLINE, EXTERNAL, PERFORMANCE_HTML)}:
        return path.read_bytes()
    source = path.read_text(encoding="utf-8")
    return expected_for(path, source).encode("utf-8")
