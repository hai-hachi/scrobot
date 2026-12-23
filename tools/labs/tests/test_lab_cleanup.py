"""Offline regression tests for lab infrastructure and configuration ownership."""
from __future__ import annotations

import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from tools.labs.shared import lab_configs, log_text, sim_speed
from tools.labs.shared.lab_ui import log_tail

ROOT = Path(__file__).resolve().parents[3]


class LabCleanupTests(unittest.TestCase):
    def test_integration_registry_roundtrip(self):
        self.assertEqual(lab_configs.path_for("nav2_integration"),
                         ROOT / "tools/labs/configs/labs/nav2_integration.yaml")
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "integration.yaml"
            self.assertIsNone(lab_configs.read("nav2_integration", path=path))
            lab_configs.save("nav2_integration", {"goal": 1}, path=path)
            self.assertEqual(lab_configs.read("nav2_integration", path=path),
                             {"goal": 1})
            self.assertIn("no automatic production publication", path.read_text())

    def test_nav2_rtf_shared_across_three_tabs(self):
        with tempfile.TemporaryDirectory() as tmp:
            with patch.object(sim_speed, "FILE", Path(tmp) / "speed.yaml"):
                self.assertEqual(sim_speed.get("integration"), 0.25)
                sim_speed.save("lighting", 0.5)
                sim_speed.save("integration", 0.3)
                self.assertEqual(sim_speed.get("nav2"), 0.3)
                self.assertEqual(sim_speed.get("tracking"), 0.3)
                self.assertEqual(sim_speed.get("integration"), 0.3)
                self.assertEqual(sim_speed.get("lighting"), 0.5)

    def test_log_sanitization_preserves_raw_file(self):
        raw = "start\x1b[31mred\x1b[0m\rend\x00\n"
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "stack.log"
            path.write_text(raw)
            self.assertEqual(log_tail(path), "startred\nend\n")
            self.assertEqual(log_text.clean(raw), "startred\nend\n")
            self.assertEqual(path.read_bytes(), raw.encode())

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

    def test_runtime_lock_is_ignored_and_not_committed(self):
        ignore = (ROOT / ".gitignore").read_text()
        self.assertIn("/tools/labs/configs/labs/*.lock", ignore)
        path = "tools/labs/configs/labs/simulation_speed.lock"
        ignored = subprocess.run(["git", "check-ignore", "--", path], cwd=ROOT,
                                 capture_output=True, check=False)
        self.assertEqual(ignored.returncode, 0)
        tracked = subprocess.check_output(["git", "ls-files", "--", path], cwd=ROOT)
        self.assertFalse(tracked.strip())


if __name__ == "__main__":
    unittest.main()
