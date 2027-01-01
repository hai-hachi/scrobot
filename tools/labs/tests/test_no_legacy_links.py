"""Prevent reintroduction of obsolete top-level laboratory aliases."""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[3]
LABS = ROOT / "tools" / "labs"
NAMES = ("camera_lab", "configs", "lab_hub", "lighting_lab",
         "mesh_lab", "mobility_lab", "mission_lab", "nav2_lab", "odometry_lab",
         "performance_lab", "shared", "tests", "yolo_lab")


class CanonicalLabPaths(unittest.TestCase):
    def test_canonical_directories_exist(self):
        for name in NAMES:
            with self.subTest(name=name):
                self.assertTrue((LABS / name).is_dir())

    def test_legacy_aliases_are_absent(self):
        for name in (*NAMES, "LAB_CONFIGS.md", "lab_configs.py", "log_text.py",
                     "stm32_drive_test.py"):
            with self.subTest(name=name):
                path = ROOT / "tools" / name
                self.assertFalse(path.is_symlink())
                self.assertFalse(path.exists())
