"""Shared action vocabulary, viewer routes and publication controls."""
from __future__ import annotations

import re
import json
from html.parser import HTMLParser
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
LABS = ["lighting_lab", "camera_lab", "mobility_lab", "odometry_lab",
        "yolo_lab", "mesh_lab", "nav2_lab", "performance_lab"]
HTML = {
    "lighting_lab": ROOT / "tools/labs/lighting_lab/index.html",
    "camera_lab": ROOT / "tools/labs/camera_lab/index.html",
    "mobility_lab": ROOT / "tools/labs/mobility_lab/index.html",
    "odometry_lab": ROOT / "tools/labs/odometry_lab/index.html",
    "yolo_lab": ROOT / "tools/labs/yolo_lab/index.html",
    "mesh_lab": ROOT / "tools/labs/mesh_lab/index.html",
    "nav2_lab": ROOT / "tools/labs/nav2_lab/planning/web/index.html",
    "performance_lab": ROOT / "tools/labs/performance_lab/web/index.html",
}
STRUCTURAL_HTML = (
    ROOT / "tools/labs/lighting_lab/web/index.html",
    ROOT / "tools/labs/camera_lab/web/index.html",
    ROOT / "tools/labs/mobility_lab/web/index.html",
    ROOT / "tools/labs/odometry_lab/web/dashboard.html",
    ROOT / "tools/labs/yolo_lab/web/index.html",
    ROOT / "tools/labs/mesh_lab/web/index.html",
    ROOT / "tools/labs/nav2_lab/planning/web/index.html",
    ROOT / "tools/labs/nav2_lab/tracking/web/index.html",
    ROOT / "tools/labs/nav2_lab/integration/web/index.html",
    ROOT / "tools/labs/mission_lab/web/index.html",
    ROOT / "tools/labs/performance_lab/web/index.html",
)

SERVERS = {
    "nav2_lab": ROOT / "tools/labs/nav2_lab/planning/web_server.py",
    **{name: ROOT / f"tools/labs/{name}/server.py" for name in LABS if name != "nav2_lab"},
}


class ActionMetadataParser(HTMLParser):
    def __init__(self):
        super().__init__()
        self.buttons = {}

    def handle_starttag(self, tag, attrs):
        if tag != "button":
            return
        attrs = dict(attrs)
        key = attrs.get("id")
        if attrs.get("onclick") == "action('/api/benchmark')":
            key = "@benchmark"
        if key:
            self.buttons.setdefault(key, []).append(attrs)


class ActionBarTests(unittest.TestCase):
    def test_explicit_action_ownership_and_order(self):
        directory = Path(__file__).parent
        plans = json.loads((directory / "action_bar_contract.json").read_text())
        pages = json.loads((directory / "contract_registry.json").read_text())["pages"]
        self.assertEqual(set(plans), {p["html"] for p in pages})
        for path, groups in plans.items():
            parser = ActionMetadataParser()
            parser.feed((ROOT / "tools/labs" / path).read_text(encoding="utf-8"))
            for group, *keys in groups:
                for i, key in enumerate(keys):
                    with self.subTest(page=path, control=key):
                        attrs, = parser.buttons[key]
                        self.assertEqual(attrs.get("data-sc-action-group"), group)
                        order = 5 + i if path.startswith("mission_lab/") and group == "config" else 10 * (i + 1)
                        self.assertEqual(attrs.get("data-sc-action-order"), str(order))

    def test_shared_action_vocabulary(self):
        layout = (ROOT / "tools/labs/shared/lab_layout.js").read_text()
        components = (ROOT / "tools/labs/shared/lab_components.js").read_text()
        for label in ("Start Sim", "Stop Sim", "Restart Sim",
                      "Run", "Save YAML", "Load YAML",
                      "Publish", "Gazebo", "RViz"):
            self.assertIn(label, layout)
        tracker = (ROOT / "tools/labs/nav2_lab/tracking/web/index.html").read_text()
        mission = (ROOT / "tools/labs/mission_lab/web/index.html").read_text()
        self.assertIn(">Run Batch</button>", tracker)
        self.assertIn(">Run Batch</button>", mission)
        self.assertIn(">Cancel Batch</button>", mission)
        self.assertIn("new Map(['session','experiment','config','viewers','other']", components)
        self.assertIn("return 'config'", components)
        self.assertIn("return 'experiment'", components)
        self.assertIn("return 'viewers'", components)
        self.assertIn("return 'session'", components)

    def test_optional_viewer_routes(self):
        for lab in ("lighting_lab", "mobility_lab", "odometry_lab", "mesh_lab"):
            with self.subTest(lab=lab):
                server = (SERVERS[lab].parent / "backend/http_api.py").read_text()
                self.assertIn("/api/gazebo-gui/open", server)
                self.assertIn("/api/gazebo-gui/close", server)
                runtime = (SERVERS[lab].parent / "backend/runtime.py").read_text()
                self.assertIn('"gazebo_gui"', server + runtime)
        nav = (SERVERS["nav2_lab"].parent / "backend/http_api.py").read_text()
        for route in ("/api/gazebo-gui/open", "/api/gazebo-gui/close",
                      "/api/rviz/open", "/api/rviz/close"):
            self.assertIn(route, nav)
        perf = (SERVERS["performance_lab"].parent / "backend/http_api.py").read_text()
        for route in ("/api/gazebo/open", "/api/gazebo/close",
                      "/api/rviz/open", "/api/rviz/close"):
            self.assertIn(route, perf)

    def test_publish_adjacent_to_yaml_save(self):
        for lab in ("mobility_lab", "odometry_lab"):
            html = HTML[lab].read_text()
            self.assertRegex(html, r'id="apply">Save .* Lab YAML</button>\s*<button\b[^>]*\bid="publish"')


if __name__ == "__main__":
    unittest.main()
