"""Compatibility import for the canonical Camera Lab HTTP handler.

The implementation lives in :mod:`camera_lab.backend.http_api`. Re-export it
here so older imports do not resolve filesystem paths relative to this shim.
"""

from camera_lab.backend.http_api import Handler

__all__ = ["Handler"]
