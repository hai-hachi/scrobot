"""Offline contracts for Nav2-style lab components and generated standalone assets."""
from __future__ import annotations

import re
import unittest

from tools.labs.shared.sync_lab_theme import (
    INLINE, EXTERNAL, PERFORMANCE_HTML, ROOT, START, END,
    LAYOUT_START, LAYOUT_END, expected_for,
)


class LabVisualStyleTests(unittest.TestCase):
    def test_all_seven_labs_use_canonical_assets(self):
        for path in (*INLINE, EXTERNAL, PERFORMANCE_HTML):
            with self.subTest(path=str(path.relative_to(ROOT))):
                text = path.read_text(encoding='utf-8')
                self.assertEqual(expected_for(path, text), text)
                if path != PERFORMANCE_HTML:
                    self.assertEqual(text.count(START), 1)
                    self.assertEqual(text.count(END), 1)
                if path != EXTERNAL:
                    self.assertEqual(text.count(LAYOUT_START), 1)
                    self.assertEqual(text.count(LAYOUT_END), 1)
                    self.assertEqual(text.count('id="scrobot-layout"'), 1)

    def test_nav2_component_dimensions_and_colors(self):
        css = (ROOT / 'tools/labs/shared/lab_theme.css').read_text()
        for token in ('--sc-bg:#0b121b', '--sc-panel:#15202b',
                      '--sc-line:#344457', '--sc-action:#42d0c2',
                      '--sc-radius:6px', '--sc-space:12px',
                      'min-height:34px', 'font-variant-numeric:tabular-nums',
                      ':focus-visible', 'var(--sc-footer-height)',
                      '@media(max-width:900px)', '@media(max-width:600px)'):
            with self.subTest(token=token):
                self.assertIn(token, css)
        self.assertNotIn('linear-gradient', css)
        self.assertNotIn('radial-gradient', css)

    def test_action_bar_geometry_and_spacing_are_shared(self):
        components = (ROOT / 'tools/labs/shared/lab_components.css').read_text()
        for token in (
            'height:64px!important',
            'min-height:64px!important',
            'grid-template-rows:16px 14px',
            'height:36px!important',
            'padding:24px 24px calc(var(--sc-footer-height,64px) + 24px)!important',
            'flex-wrap:nowrap!important',
            '@media(max-width:900px)',
            'body > footer.sc-actionbar',
            'body:has(> .sc-actionbar) .sc-shell > main.sc-content',
        ):
            with self.subTest(token=token):
                self.assertIn(token, components)

        self.assertNotIn("body :is(.sc-actionbar,.actionbar)", components)
        components_js = (ROOT / 'tools/labs/shared/lab_components.js').read_text()
        self.assertIn('function actionBarClearance()', components_js)
        self.assertIn('function mastheadClearance()', components_js)
        self.assertIn("const footer=q('.sc-actionbar')", components_js)
        self.assertIn("setProperty('--sc-footer-height'", components_js)
        self.assertIn("setProperty('--sc-masthead-height'", components_js)
        self.assertNotIn("footerState.classList.add('sc-experiment-status')", components_js)

        theme = (ROOT / 'tools/labs/shared/lab_theme.css').read_text()
        self.assertNotIn('body.sc-lab .sc-actionbar{position:fixed', theme)
        mission = (ROOT / 'tools/labs/mission_lab/web/style.css').read_text()
        self.assertNotIn('.mission-lab .actionbar .action-status{', mission)
        planner = (ROOT / 'tools/labs/nav2_lab/planning/web/style.css').read_text()
        tracker = (ROOT / 'tools/labs/nav2_lab/tracking/web/style.css').read_text()
        integration = (ROOT / 'tools/labs/nav2_lab/integration/web/style.css').read_text()
        self.assertNotIn('.action-status{flex:0 1 185px', planner)
        self.assertNotIn('.tracker-lab>.actionbar .action-status{', tracker)
        self.assertNotIn('.integration-lab .action-status{', integration)
        for local in (planner,tracker,integration):
            self.assertNotIn('.actionbar', local)
            self.assertNotIn('.action-status', local)

    def test_layout_keeps_existing_controls_and_does_not_call_services(self):
        js = (ROOT / 'tools/labs/shared/lab_layout.js').read_text()
        self.assertNotIn('cloneNode(', js)
        self.assertNotIn('.innerHTML', js)
        self.assertNotRegex(js, r'\b(?:fetch|XMLHttpRequest|WebSocket)\s*\(')
        self.assertIn('originalIds', js)
        self.assertIn('ResizeObserver', js)
        self.assertIn('aria-controls', js)
        self.assertIn('scrobot:layout-ready', js)

    def test_hub_session_toolbar_is_not_an_experiment_actionbar(self):
        hub = (ROOT / "tools/labs/lab_hub/web/index.html").read_text(encoding="utf-8")
        hub_style = (ROOT / "tools/labs/lab_hub/web/style.css").read_text(encoding="utf-8")
        components = (ROOT / "tools/labs/shared/lab_components.css").read_text(encoding="utf-8")
        self.assertIn('<footer class="sc-hub-toolbar"', hub)
        self.assertNotIn(".content", hub_style)
        self.assertNotIn(".main", hub_style)
        self.assertNotIn(".actionbar", hub_style)
        self.assertIn("body > footer.sc-actionbar", components)
        self.assertNotIn("body > footer.sc-hub-toolbar", components)

    def test_runtime_log_panels_remain_inside_their_main_workspace(self):
        for relative in (
            "tools/labs/mobility_lab/web/index.html",
            "tools/labs/odometry_lab/web/dashboard.html",
        ):
            with self.subTest(path=relative):
                html = (ROOT / relative).read_text(encoding="utf-8")
                main = re.search(r"<main\b[\s\S]*?</main>", html)
                self.assertIsNotNone(main, relative)
                self.assertIn("Runtime logs", main.group(0), relative)
                self.assertNotRegex(
                    html,
                    r"</main>\s*<div class=\"(?:wrap|shell)\"[^>]*>\s*<section",
                )

    def test_existing_html_control_ids_remain_unique(self):
        for path in (*INLINE, PERFORMANCE_HTML):
            with self.subTest(path=str(path.relative_to(ROOT))):
                ids = re.findall(r'\bid="([^"]+)"', path.read_text())
                self.assertGreater(len(ids), 20)
                self.assertEqual(len(ids), len(set(ids)))


if __name__ == '__main__':
    unittest.main()
