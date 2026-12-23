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

    def test_external_theme_is_markerless_and_idempotent(self):
        path = sync_lab_theme.EXTERNAL
        original = path.read_text(encoding="utf-8")
        rendered = sync_lab_theme.expected_for(path, original)
        self.assertNotIn("SCROBOT_LAB_THEME_BEGIN", rendered)
        self.assertNotIn("SCROBOT_LAB_THEME_END", rendered)
        self.assertIn("body.sc-lab .sc-hero > .sc-status-messages > #notice.error", rendered)
        self.assertIn("background:#40242b", rendered)
        self.assertEqual(sync_lab_theme.expected_for(path, rendered), rendered)

    def test_legacy_external_theme_markers_are_removed(self):
        shared = sync_lab_theme.shared_css()
        legacy = (
            "/* lab-specific CSS */\n" + sync_lab_theme.START + "\n" +
            shared + "\n" + sync_lab_theme.END + "\n"
        )
        rendered = sync_lab_theme.render_external(legacy)
        self.assertNotIn(sync_lab_theme.START, rendered)
        self.assertNotIn(sync_lab_theme.END, rendered)
        self.assertIn("/* lab-specific CSS */", rendered)
        self.assertTrue(rendered.rstrip().endswith(shared))

    def test_performance_html_drops_legacy_theme_text_after_document(self):
        path = sync_lab_theme.PERFORMANCE_HTML
        original = path.read_text(encoding="utf-8")
        rendered = web_assets.read_web_asset(path).decode("utf-8")
        self.assertNotIn(sync_lab_theme.START, rendered)
        self.assertNotIn(sync_lab_theme.END, rendered)
        self.assertTrue(rendered.rstrip().endswith("</html>"))
        self.assertEqual(sync_lab_theme.expected_for(path, rendered), rendered)

        legacy = (
            original.rstrip() + "\n\n" + sync_lab_theme.START + "\n" +
            sync_lab_theme.shared_css() + "\n" + sync_lab_theme.END + "\n"
        )
        migrated = sync_lab_theme.expected_for(path, legacy)
        self.assertNotIn(sync_lab_theme.START, migrated)
        self.assertNotIn(sync_lab_theme.END, migrated)
        self.assertTrue(migrated.rstrip().endswith("</html>"))
        self.assertEqual(sync_lab_theme.expected_for(path, migrated), migrated)

    def test_other_assets_unchanged(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "app.js"
            path.write_bytes(b"console.log('lab');")
            self.assertEqual(web_assets.read_web_asset(path), path.read_bytes())
