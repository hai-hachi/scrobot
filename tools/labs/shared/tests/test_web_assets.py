import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from tools.labs.shared import web_assets
from tools.labs.shared import sync_lab_theme


class WebAssetsTests(unittest.TestCase):
    def test_all_snapshots_match_canonical_assets(self):
        for path in (*sync_lab_theme.INLINE, sync_lab_theme.EXTERNAL,
                     sync_lab_theme.PERFORMANCE_HTML):
            with self.subTest(path=path):
                self.assertEqual(web_assets.read_web_asset(path), path.read_bytes())

    def test_live_theme_update_without_snapshot_write(self):
        path = sync_lab_theme.INLINE[0]
        original = path.read_bytes()
        with tempfile.TemporaryDirectory() as directory:
            theme = Path(directory) / "theme.css"
            theme.write_text("/* live theme test */", encoding="utf-8")
            with patch.object(sync_lab_theme, "THEME", theme):
                rendered = web_assets.read_web_asset(path)
        self.assertIn(b"/* live theme test */", rendered)
        self.assertEqual(path.read_bytes(), original)

    def test_other_assets_unchanged(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "app.js"
            path.write_bytes(b"console.log('lab');")
            self.assertEqual(web_assets.read_web_asset(path), path.read_bytes())
