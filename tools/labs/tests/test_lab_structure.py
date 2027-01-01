"""Static lab entrypoint, diagnostics and canonical HTML structure contracts."""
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


class LabStructureTests(unittest.TestCase):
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


if __name__ == "__main__":
    unittest.main()
