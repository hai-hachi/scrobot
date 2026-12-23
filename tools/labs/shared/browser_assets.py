"""Explicit allowlist of canonical browser assets, independent of ROS."""
from pathlib import Path

_COMPONENTS = {
    "/lab-components.js": "lab_components.js",
    "/lab-components.css": "lab_components.css",
    "/lab-theme.css": "lab_theme.css",
}
_NAV2 = {
    **_COMPONENTS,
    "/plotly-theme.js": "plotly_theme.js",
    "/config-inspector.js": "config_inspector.js",
    "/court-map.js": "court_map.js",
    "/batch-scorecard.js": "batch_scorecard.js",
}


def browser_asset(route, *, nav2=False):
    """Return (path, MIME) for an allowed route, otherwise None."""
    filename = (_NAV2 if nav2 else _COMPONENTS).get(route)
    if filename is None:
        return None
    mime = "text/css" if filename.endswith(".css") else "application/javascript"
    return Path(__file__).resolve().parent / filename, mime + "; charset=utf-8"
