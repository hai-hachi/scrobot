import os
from pathlib import Path
import tempfile
import unittest

from tools.labs.shared.python_env import lab_python_environment


class LabPythonEnvironmentTests(unittest.TestCase):
    def test_preserves_ros_workspace_and_adds_canonical_import_roots(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            ros_path = "/opt/ros/jazzy/lib/python3.12/site-packages"
            base = {
                "PATH": "/usr/bin",
                "ROS_DISTRO": "jazzy",
                "PYTHONPATH": os.pathsep.join((ros_path, "/custom/python")),
            }
            env = lab_python_environment(root, base=base)
            self.assertEqual(env["PATH"], "/usr/bin")
            self.assertEqual(env["ROS_DISTRO"], "jazzy")
            self.assertEqual(
                env["PYTHONPATH"].split(os.pathsep),
                [str(root / "tools" / "labs"), str(root), ros_path, "/custom/python"],
            )
            self.assertEqual(base["PYTHONPATH"], os.pathsep.join((ros_path, "/custom/python")))

    def test_overrides_are_applied_after_base_environment(self):
        env = lab_python_environment(
            Path("/tmp/scrobot"),
            base={"ROS_DOMAIN_ID": "0", "ROS_LOCALHOST_ONLY": "1"},
            overrides={
                "ROS_DOMAIN_ID": "81",
                "GZ_PARTITION": "scrobot_mission_lab",
                "ROS_LOCALHOST_ONLY": None,
            },
        )
        self.assertEqual(env["ROS_DOMAIN_ID"], "81")
        self.assertEqual(env["GZ_PARTITION"], "scrobot_mission_lab")
        self.assertNotIn("ROS_LOCALHOST_ONLY", env)

    def test_existing_canonical_paths_are_not_duplicated(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            entries = [str(root / "tools" / "labs"), str(root), "/custom"]
            env = lab_python_environment(root, base={"PYTHONPATH": os.pathsep.join(entries)})
            self.assertEqual(env["PYTHONPATH"].split(os.pathsep), entries)

    def test_invalid_override_values_are_rejected(self):
        with self.assertRaises(TypeError):
            lab_python_environment(Path("/tmp/scrobot"), overrides={"ROS_DOMAIN_ID": 81})
        with self.assertRaises(ValueError):
            lab_python_environment(Path("/tmp/scrobot"), overrides={"": "invalid"})


if __name__ == "__main__":
    unittest.main()
