"""Static checks of shared visual consistency without starting Gazebo or a browser."""
from __future__ import annotations

import re
import unittest
from pathlib import Path

from tools.shared.sync_lab_theme import INLINE, EXTERNAL, ROOT, START, END, render

LABS = ("lighting_lab", "camera_lab", "mobility_lab", "odometry_lab",
        "yolo_lab", "mesh_lab", "performance_lab")


class LabVisualStyleTests(unittest.TestCase):
    def test_all_seven_labs_use_identical_theme(self):
        for path in (*INLINE, EXTERNAL):
            with self.subTest(path=str(path.relative_to(ROOT))):
                source = path.read_text(encoding="utf-8")
                self.assertEqual(source.count(START), 1)
                self.assertEqual(source.count(END), 1)
                self.assertEqual(render(source, inline=path in INLINE), source)

    def test_palette_and_compact_interface_contract(self):
        theme = (ROOT / "tools/shared/lab_theme.css").read_text()
        for token in ("--sc-bg:#0b1420", "--sc-panel:#132233",
                      "--sc-action:#6abce7", "--sc-success:#51c79b",
                      "--sc-warning:#eebd75", "--sc-danger:#e58392",
                      "font-variant-numeric:tabular-nums", ":focus-visible",
                      "@media(max-width:720px)"):
            with self.subTest(token=token):
                self.assertIn(token, theme)
        self.assertNotIn("linear-gradient", theme)
        self.assertNotIn("radial-gradient", theme)

    def test_existing_html_control_ids_are_unique(self):
        for path in INLINE:
            with self.subTest(path=path.name):
                html = path.read_text()
                ids = re.findall(r'\bid="([^"]+)"', html)
                self.assertEqual(len(ids), len(set(ids)))

    def test_lab_entrypoints_exist(self):
        for name in LABS:
            with self.subTest(lab=name):
                self.assertTrue((ROOT / "tools" / name / "server.py").is_file())


if __name__ == "__main__":
    unittest.main()
