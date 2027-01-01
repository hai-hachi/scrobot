"""Offline headless startup and owned-process shutdown contracts."""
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


class RuntimeLifecycleTests(unittest.TestCase):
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

    def test_mesh_both_launch_profiles_are_headless(self):
        script = (ROOT / "tools/labs/mesh_lab/backend/runtime.py").read_text()
        self.assertEqual(script.count('"headless:=true"'), 2)
        self.assertNotIn('"headless:=true", "headless:=true"', script)

    def test_managed_runtime_shutdown_uses_shared_process_helper(self):
        modules = {
            "Camera": "tools/labs/camera_lab/backend/runtime.py",
            "Lighting": "tools/labs/lighting_lab/backend/runtime.py",
            "Mesh": "tools/labs/mesh_lab/backend/runtime.py",
            "Mobility": "tools/labs/mobility_lab/backend/runtime.py",
            "Odometry": "tools/labs/odometry_lab/backend/runtime.py",
            "Performance": "tools/labs/performance_lab/backend/runtime.py",
            "YOLO": "tools/labs/yolo_lab/backend/runtime.py",
            "Mission": "tools/labs/mission_lab/backend/runtime.py",
            "Nav2 Planner": "tools/labs/nav2_lab/planning/backend/runtime.py",
            "Nav2 Tracker": "tools/labs/nav2_lab/tracking/service.py",
            "Lab Hub": "tools/labs/lab_hub/runtime.py",
        }
        for label, path in modules.items():
            with self.subTest(runtime=label):
                content = (ROOT / path).read_text(encoding="utf-8")
                self.assertIn(
                    "stop_process",
                    content,
                    f"{label} must use the shared owned-process shutdown helper",
                )

        # Nav2 Tracker also needs its ROS-domain cleanup because a launch
        # parent may exit before all Gazebo/controller descendants do.
        tracker = (ROOT / modules["Nav2 Tracker"]).read_text(encoding="utf-8")
        self.assertIn("cleanup_owned_session", tracker)


if __name__ == "__main__":
    unittest.main()
