"""Static developer-lab UI conventions (no Gazebo/ROS installation required).

Run from the repository root:
    python3 -m unittest tools.labs.tests.test_lab_ui_consistency -v
"""
from __future__ import annotations

import re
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
    ROOT / "tools/labs/lab_hub/web/index.html",
)

SERVERS = {
    "nav2_lab": ROOT / "tools/labs/nav2_lab/planning/web_server.py",
    **{name: ROOT / f"tools/labs/{name}/server.py" for name in LABS if name != "nav2_lab"},
}


class LabInterfaceTests(unittest.TestCase):
    def test_server_entrypoints(self):
        for lab in LABS:
            with self.subTest(lab=lab):
                self.assertTrue((ROOT / f"tools/labs/{lab}/server.py").is_file())
                source = SERVERS[lab].read_text(encoding="utf-8")
                self.assertIn("open_new_tab", source)
                self.assertIn("--no-browser", source)

    def test_runtime_log_panels_at_end(self):
        for lab, path in HTML.items():
            with self.subTest(lab=lab):
                html = path.read_text(encoding="utf-8")
                self.assertRegex(
                    html,
                    r"(?i)runtime logs|process diagnostics|<summary>\s*logs\s*</summary>"
                )
                self.assertIn("<details", html)
                ids = re.findall(r'\bid="([^"]+)"', html)
                self.assertEqual(len(ids), len(set(ids)), f"Duplicate HTML IDs in {lab}")

    def test_canonical_html_shells(self):
        """Every current lab dashboard authors one semantic main workspace."""
        for path in STRUCTURAL_HTML:
            with self.subTest(path=path.relative_to(ROOT)):
                html = path.read_text(encoding="utf-8")
                mains = re.findall(r"<main\b([^>]*)>", html, flags=re.IGNORECASE)
                self.assertEqual(len(mains), 1, "expected one main landmark")
                match = re.search(r'\bclass=["\']([^"\']*)["\']', mains[0])
                self.assertIsNotNone(match, "main must declare its semantic class")
                classes = set(match.group(1).split())
                self.assertIn("sc-content", classes)
                self.assertNotIn("content", classes)
                self.assertEqual(html.count('class="sc-shell"'), 1)

    def test_headless_baseline(self):
        launch = ROOT / "src/scrobot_simulation/launch"
        gazebo = (launch / "gazebo.launch.py").read_text()
        simulation = (launch / "simulation.launch.py").read_text()
        self.assertIn("IfElseSubstitution(headless", gazebo)
        for source in (gazebo, simulation):
            self.assertIn("default_value='false'", source)
            self.assertIn("'headless'", source)
        for name in ("mobility_lab.launch.py", "odometry_lab.launch.py"):
            self.assertIn("headless", (launch / name).read_text())
        # Planner Lab invokes gz -s directly rather than passing a
        # headless argument into gazebo.launch.py.
        nav2 = (ROOT / "tools/labs/nav2_lab/planning/launch/planning.launch.py").read_text()
        self.assertIn('"gz_args": ["-r -s -v 3 "', nav2)
        performance = (ROOT / "tools/labs/performance_lab/backend/runtime.py").read_text()
        self.assertIn('"use_sim_time:=true","headless:=true"', performance)

    def test_opening_workspace_does_not_start_simulation(self):
        """A Hub-launched backend is idle until its lab receives Start Simulation."""
        lighting_server = (ROOT / "tools/labs/lighting_lab/server.py").read_text()
        lighting_runtime = (ROOT / "tools/labs/lighting_lab/backend/runtime.py").read_text()
        self.assertIn("auto_start=False", lighting_server)
        self.assertIn("def __init__(self, settings, launch, workdir, source, *, auto_start=False)", lighting_runtime)
        self.assertIn("if launch and auto_start:", lighting_runtime)

        mesh_server = (ROOT / "tools/labs/mesh_lab/server.py").read_text()
        mesh_runtime = (ROOT / "tools/labs/mesh_lab/backend/runtime.py").read_text()
        self.assertIn("Runtime(Path(folder), launch=False)", mesh_server)
        self.assertIn("def __init__(self, root: Path, launch=False", mesh_runtime)
        self.assertIn('"/api/start"', (ROOT / "tools/labs/mesh_lab/backend/http_api.py").read_text())

        mobility_runtime = (ROOT / "tools/labs/mobility_lab/backend/runtime.py").read_text()
        mobility_init = mobility_runtime.split("def __init__(self, attach=False):", 1)[1].split("def _ensure_bridge", 1)[0]
        self.assertIn("self.bridge = None", mobility_init)
        self.assertNotIn("self.restart()", mobility_init)
        self.assertIn("def start_simulation(self):", mobility_runtime)
        self.assertIn('"/api/simulation/start"', (ROOT / "tools/labs/mobility_lab/backend/http_api.py").read_text())

        odometry_runtime = (ROOT / "tools/labs/odometry_lab/backend/runtime.py").read_text()
        odometry_init = odometry_runtime.split("def __init__(self,attach=False):", 1)[1].split("def _ensure_bridge", 1)[0]
        self.assertIn("self.bridge=None", odometry_init)
        self.assertNotIn("self.restart()", odometry_init)
        self.assertIn("def start_simulation(self):", odometry_runtime)
        self.assertIn('"/api/simulation/start"', (ROOT / "tools/labs/odometry_lab/backend/http_api.py").read_text())

        hub_runtime = (ROOT / "tools/labs/lab_hub/runtime.py").read_text()
        self.assertIn("lab.entrypoint), '--no-browser'", hub_runtime)
        self.assertIn("Opening a workspace starts only its web backend", hub_runtime)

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

    def test_odometry_results_state_is_shared_through_batch_manager_api(self):
        dashboard = (ROOT / "tools/labs/odometry_lab/web/dashboard.html").read_text(encoding="utf-8")
        main_script = dashboard.split('<script id="odo-pipeline-batch-manager">', 1)[0]
        batch_script = dashboard.split('<script id="odo-pipeline-batch-manager">', 1)[1]

        # The main dashboard and the batch-manager IIFE have separate scopes.
        # Keep the results-request flag private and expose an explicit accessor.
        self.assertNotIn("resultsRequested", main_script)
        self.assertIn("isResultsRequested:()=>resultsRequested", batch_script)
        self.assertIn(
            "window.SCROBOTODOMETRYBatch?.isResultsRequested?.()===true",
            main_script,
        )
        self.assertIn("resultsRevision:()=>loadedResultsRevision", batch_script)
        self.assertIn("document.addEventListener('click',event=>", batch_script)
        self.assertIn("event.target?.closest?.('#sc-odometry-experiment-tab')", batch_script)
        self.assertIn(
            "resultsRevision:window.SCROBOTODOMETRYBatch?.resultsRevision?.()??-1",
            main_script,
        )
        self.assertIn('renderTrajectoryPlot({...s.trajectory,reference,configurations:matchingConfigurations})', main_script)
        for plot_id in (
            '"metric-position"',
            '"metric-yaw"',
            '"metric-linear-velocity"',
            '"metric-angular-velocity"',
        ):
            self.assertIn(plot_id, main_script)

    def test_publish_adjacent_to_yaml_save(self):
        for lab in ("mobility_lab", "odometry_lab"):
            html = HTML[lab].read_text()
            self.assertRegex(html, r'id="apply">Save .* Lab YAML</button><button id="publish"')


if __name__ == "__main__":
    unittest.main()
