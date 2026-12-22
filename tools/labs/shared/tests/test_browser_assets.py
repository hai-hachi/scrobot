import unittest
from tools.labs.shared.browser_assets import browser_asset


class BrowserAssetsTests(unittest.TestCase):
    def test_components_and_court_map_are_available_to_both_servers(self):
        for route in ("/lab-components.js", "/lab-components.css", "/court-map.js"):
            self.assertEqual(browser_asset(route), browser_asset(route, nav2=True))
            path, mime = browser_asset(route)
            self.assertTrue(path.is_file())
            self.assertIn("charset=utf-8", mime)

    def test_nav2_assets(self):
        for route in ("/plotly-theme.js", "/config-inspector.js",
                      "/batch-scorecard.js"):
            self.assertIsNone(browser_asset(route))
            path, mime = browser_asset(route, nav2=True)
            self.assertTrue(path.is_file())
            self.assertEqual(mime, "application/javascript; charset=utf-8")

    def test_unknown_paths_are_not_served(self):
        for route in ("/../server.py", "/lab_components.js", "/unknown.js"):
            self.assertIsNone(browser_asset(route, nav2=True))
