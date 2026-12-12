"""Static cross-branch merge regression: the wheel limiter is in the production pipeline."""
import unittest
from pathlib import Path
import xml.etree.ElementTree as ET
import ast

ROOT = Path(__file__).resolve().parents[1]


class MergeSafetyTests(unittest.TestCase):
    def test_pipeline_routes_through_coupled_wheel_limit(self):
        text = (ROOT/"src/scrobot_control/config/command_pipeline.yaml").read_text()
        self.assertIn("cmd_vel_in_topic: /cmd_vel_wheel_limited", text)
        self.assertIn("input_topic: /cmd_vel_smoothed", text)
        self.assertIn("output_topic: /cmd_vel_wheel_limited", text)
        self.assertIn("max_wheel_rpm: 100.0", text)

    def test_launch_starts_limiter_before_collision_monitor(self):
        text = (ROOT/"src/scrobot_control/launch/control_stack.launch.py").read_text()
        ast.parse(text)
        self.assertIn("executable='wheel_speed_limiter'", text)
        tail = text[text.index("return LaunchDescription(["):]
        self.assertLess(tail.index("        velocity_smoother,"), tail.index("        wheel_speed_limiter,"))
        self.assertLess(tail.index("        wheel_speed_limiter,"), tail.index("        collision_monitor,"))

    def test_installed_executable_and_kinematics_regression(self):
        cmake = (ROOT/"src/scrobot_control/CMakeLists.txt").read_text()
        self.assertIn("scripts/wheel_speed_limiter.py", cmake)
        src = (ROOT/"src/scrobot_control/scripts/wheel_speed_limiter.py").read_text()
        ast.parse(src)
        self.assertIn("def constrain_twist(", src)


if __name__ == "__main__":
    unittest.main()
