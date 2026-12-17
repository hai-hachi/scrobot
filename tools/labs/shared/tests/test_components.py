"""Offline contract tests for the lab-wide component layer."""
from __future__ import annotations

import unittest
from pathlib import Path

from tools.labs.shared.browser_assets import browser_asset
from tools.labs.shared.sync_lab_theme import INLINE, PERFORMANCE_HTML, ROOT, expected_for


class SharedComponentContracts(unittest.TestCase):
    def test_standalone_bundle_is_synchronized(self):
        for path in (*INLINE, PERFORMANCE_HTML):
            with self.subTest(path=path):
                source = path.read_text()
                self.assertIn('id="scrobot-components"', source)
                self.assertEqual(source.count('SCROBOT_LAB_COMPONENTS_BEGIN'), 1)
                self.assertEqual(expected_for(path, source), source)

    def test_nav2_sections_use_same_assets(self):
        root = ROOT / 'tools/labs/nav2_lab'
        for path in [root / 'planning/web/index.html', root / 'tracking/web/index.html', root / 'integration/web/index.html']:
            with self.subTest(path=path):
                html = path.read_text()
                self.assertIn('/lab-components.js', html)
                self.assertIn('/lab-components.css', html)
        entrypoint = (root / 'planning/web_server.py').read_text()
        self.assertIn('from planning.http_api import Handler', entrypoint)
        backend = (root / 'planning/http_api.py').read_text()
        self.assertIn('browser_asset(path,nav2=True)', backend)
        for route, filename, mime in (
            ('/lab-components.js', 'lab_components.js', 'application/javascript'),
            ('/lab-components.css', 'lab_components.css', 'text/css'),
        ):
            with self.subTest(route=route):
                source, content_type = browser_asset(route, nav2=True)
                self.assertEqual(source, ROOT / 'tools/labs/shared' / filename)
                self.assertTrue(source.is_file())
                self.assertEqual(content_type, mime + '; charset=utf-8')

    def test_single_native_viewer_buttons(self):
        html = (ROOT / 'tools/labs/mesh_lab/index.html').read_text()
        self.assertIn('id="rviz-toggle"', html)
        self.assertNotIn('>Open RViz</button><button', html)
        performance = (ROOT / 'tools/labs/performance_lab/web/index.html').read_text()
        for item in ('gazebo-toggle', 'rviz-toggle'):
            self.assertIn(f'id="{item}"', performance)
        for old in ('gazebo-open', 'gazebo-close', 'rviz-open', 'rviz-close'):
            self.assertNotIn(f'id="{old}"', performance)
        js = (ROOT / 'tools/labs/performance_lab/web/app.js').read_text()
        self.assertIn('Boolean(status?.gazebo_gui?.running)', js)
        self.assertIn('Boolean(status?.rviz_running)', js)

    def test_components_do_not_issue_ros_or_setting_requests(self):
        js = (ROOT / 'tools/labs/shared/lab_components.js').read_text()
        self.assertNotIn('fetch(', js)
        self.assertNotIn('XMLHttpRequest', js)
        self.assertIn('scrobot.lab.descriptions.v1', js)
        self.assertIn('sc-topic-table', js)
        self.assertIn('sc-log-controls', js)
        self.assertIn('sc-action-cluster', js)

if __name__ == '__main__':
    unittest.main()
