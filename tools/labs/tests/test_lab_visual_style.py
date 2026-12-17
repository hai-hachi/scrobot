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

    def test_layout_keeps_existing_controls_and_does_not_call_services(self):
        js = (ROOT / 'tools/labs/shared/lab_layout.js').read_text()
        self.assertNotIn('cloneNode(', js)
        self.assertNotIn('.innerHTML', js)
        self.assertNotRegex(js, r'\b(?:fetch|XMLHttpRequest|WebSocket)\s*\(')
        self.assertIn('originalIds', js)
        self.assertIn('ResizeObserver', js)
        self.assertIn('aria-controls', js)
        self.assertIn('scrobot:layout-ready', js)

    def test_existing_html_control_ids_remain_unique(self):
        for path in (*INLINE, PERFORMANCE_HTML):
            with self.subTest(path=str(path.relative_to(ROOT))):
                ids = re.findall(r'\bid="([^"]+)"', path.read_text())
                self.assertGreater(len(ids), 20)
                self.assertEqual(len(ids), len(set(ids)))


if __name__ == '__main__':
    unittest.main()
