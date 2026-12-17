import unittest
from tools.labs.lab_hub.visual_preview import PAGES, preview

class VisualPreviewTests(unittest.TestCase):
    def test_all_pages_inline_local_assets(self):
        for key in PAGES:
            with self.subTest(key=key):
                html = preview(key)
                self.assertNotRegex(html, r'<link[^>]*href="/[^"]+\.css"')
                self.assertNotRegex(html, r'<script[^>]*src="/')
                self.assertIn('connect-src', html)
                self.assertIn('<style', html)
                self.assertIn('scrobot:components-ready', html)

if __name__ == '__main__':
    unittest.main()
