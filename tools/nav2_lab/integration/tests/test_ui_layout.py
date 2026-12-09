"""UI structure parity with Planner/Tracker Labs, no ROS dependency."""
from html.parser import HTMLParser
from pathlib import Path
import unittest

LAB = Path(__file__).resolve().parents[2]
PLANNER = LAB / "planning" / "web"
INTEGRATION = LAB / "integration" / "web"


class HTMLNodes(HTMLParser):
    def __init__(self):
        super().__init__()
        self.ids = []
        self.classes = []
        self.links = []
        self.inputs = {}
    def handle_starttag(self, tag, attrs):
        attr = dict(attrs)
        if "id" in attr:
            self.ids.append(attr["id"])
            if tag == "input":
                self.inputs[attr["id"]] = attr
        if "class" in attr:
            self.classes.extend(attr["class"].split())
        if tag == "a":
            self.links.append(attr.get("href"))


def nodes(path):
    doc = HTMLNodes()
    doc.feed(path.read_text(encoding="utf-8"))
    return doc


class IntegrationLayoutTests(unittest.TestCase):
    def test_court_and_four_placement_controls_match_planner(self):
        planner = nodes(PLANNER / "index.html")
        integration = nodes(INTEGRATION / "index.html")
        ids = (
            "courtMap", "courtSurface", "courtObstacles", "courtDraft",
            "court-pick", "court-coordinates", "pick-next",
            "robot-x", "robot-y", "robot-yaw",
            "goal-x", "goal-y", "goal-yaw",
            "obstacle-x", "obstacle-y", "box-size",
            "human-ax", "human-ay", "human-bx", "human-by", "human-speed",
            "obstacle-list",
        )
        for name in ids:
            with self.subTest(name=name):
                self.assertIn(name, planner.ids)
                self.assertIn(name, integration.ids)
        self.assertEqual(integration.inputs["box-size"]["type"], "range")
        self.assertEqual(integration.inputs["human-speed"]["type"], "range")
        self.assertEqual(len(integration.ids), len(set(integration.ids)))

    def test_diagnostics_and_footer_have_existing_lab_shape(self):
        page = nodes(INTEGRATION / "index.html")
        for name in (
            "run-diagnostics", "diagnostics-content", "planner-status-grid",
            "readiness", "performance-columns", "frequency-table",
            "lab-logs", "actionbar", "actions", "action-status",
        ):
            self.assertIn(name, page.classes)
        for name in (
            "map-state", "costmap-state", "tf-state", "topic-rate-rows",
            "process-rows", "gpu-rows", "stack-log", "run-log",
            "gazebo-log", "rviz-log", "load-settings", "reset", "start",
            "run", "cancel", "stop", "gz-toggle", "rviz-toggle",
        ):
            self.assertIn(name, page.ids)
        self.assertTrue({"/", "/tracker", "/integration"}.issubset(page.links))

    def test_styles_use_shared_planner_layout_and_bar(self):
        main_css = (PLANNER / "style.css").read_text(encoding="utf-8")
        local_css = (INTEGRATION / "style.css").read_text(encoding="utf-8")
        html = (INTEGRATION / "index.html").read_text(encoding="utf-8")
        self.assertIn(".planner-lab #scene-panel .scene-layout{grid-template-columns:", main_css)
        self.assertIn("body:has(#scene-panel) .actionbar{position:fixed;", main_css)
        self.assertIn('id="scene-panel"', html)
        self.assertNotIn("minmax(290px,.9fr)", local_css)
        self.assertIn('src="/lab-rtf.js"', html)


if __name__ == "__main__":
    unittest.main()
