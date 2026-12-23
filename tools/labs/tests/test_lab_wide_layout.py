"""Full-width lab layout contracts for high-resolution desktop monitors."""
from pathlib import Path
import unittest

ROOT=Path(__file__).resolve().parents[3]


class LabWideLayoutTests(unittest.TestCase):
    def _css(self, relative):
        return (ROOT / relative).read_text(encoding="utf-8")

    def test_standalone_main_has_no_1800px_cap(self):
        css=self._css("tools/labs/shared/lab_theme.css")
        self.assertIn("main.sc-content{display:block;width:100%;max-width:none",css)
        self.assertIn("@media(min-width:1900px)",css)
        self.assertIn("grid-template-columns:minmax(350px,min(27vw,560px))",css)

    def test_hub_is_fluid_and_four_groups_use_grid(self):
        css=self._css("tools/labs/lab_hub/web/style.css")
        self.assertIn("#hub-view-root{width:100%;max-width:none",css)
        self.assertNotIn(".content{",css)
        self.assertNotIn(".actionbar{",css)
        self.assertIn(".group-cards{grid-template-columns:repeat(4,minmax(0,1fr))}",css)
        self.assertIn(".recipes{grid-template-columns:repeat(5,minmax(0,1fr))}",css)

    def test_nav2_content_and_actionbars_fill_width(self):
        for path,marker in (
            ("tools/labs/nav2_lab/planning/web/style.css",".planner-lab .sc-shell main.sc-content{width:100%;max-width:none"),
            ("tools/labs/nav2_lab/tracking/web/style.css",".tracker-lab .sc-shell main.sc-content{width:100%;max-width:none"),
            ("tools/labs/nav2_lab/integration/web/style.css",".integration-lab .sc-shell main.sc-content{width:100%;max-width:none"),
            ("tools/labs/nav2_lab/web/style.css",".layout .content{width:100%;max-width:none"),
        ):
            with self.subTest(path=path):
                self.assertIn(marker,self._css(path))
        self.assertIn("body > footer.sc-actionbar",self._css("tools/labs/shared/lab_components.css"))
        for path in (
            "tools/labs/nav2_lab/planning/web/style.css",
            "tools/labs/nav2_lab/tracking/web/style.css",
            "tools/labs/nav2_lab/integration/web/style.css",
        ):
            with self.subTest(actionbar_css=path):
                local = self._css(path)
                self.assertNotIn(".actionbar", local)
                self.assertNotIn(".action-status", local)

    def test_browser_matrix_includes_native_2k(self):
        from tools.labs.shared.browser_layout_check import WIDTHS
        self.assertIn(2560,WIDTHS)
        self.assertIn(1920,WIDTHS)
        self.assertIn(390,WIDTHS)


if __name__=="__main__":
    unittest.main()
