"""Offline contracts for Nav2-style lab components and generated standalone assets."""
from __future__ import annotations

import re
import unittest

from tools.labs.shared.sync_lab_theme import (
    INLINE, EXTERNAL, PERFORMANCE_HTML, ROOT, START, END,
    LAYOUT_START, LAYOUT_END, expected_for, shared_css,
)


class LabVisualStyleTests(unittest.TestCase):
    def test_all_seven_labs_use_canonical_assets(self):
        for path in (*INLINE, EXTERNAL, PERFORMANCE_HTML):
            with self.subTest(path=str(path.relative_to(ROOT))):
                text = path.read_text(encoding='utf-8')
                self.assertEqual(expected_for(path, text), text)
                if path == EXTERNAL:
                    self.assertEqual(text.count(START), 0)
                    self.assertEqual(text.count(END), 0)
                    self.assertTrue(text.rstrip().endswith(shared_css()))
                elif path == PERFORMANCE_HTML:
                    self.assertEqual(text.count(START), 0)
                    self.assertEqual(text.count(END), 0)
                    self.assertTrue(text.rstrip().endswith("</html>"))
                else:
                    self.assertEqual(text.count(START), 1)
                    self.assertEqual(text.count(END), 1)
                if path != EXTERNAL:
                    self.assertEqual(text.count(LAYOUT_START), 1)
                    self.assertEqual(text.count(LAYOUT_END), 1)
                    self.assertEqual(text.count('id="scrobot-layout"'), 1)

    def test_performance_html_migrates_legacy_raw_theme_tail(self):
        original = PERFORMANCE_HTML.read_text(encoding='utf-8')
        legacy = (
            original.rstrip() + "\n\n" + START + "\n" +
            shared_css() + "\n" + END + "\n"
        )
        rendered = expected_for(PERFORMANCE_HTML, legacy)
        self.assertNotIn(START, rendered)
        self.assertNotIn(END, rendered)
        self.assertTrue(rendered.rstrip().endswith("</html>"))
        self.assertEqual(expected_for(PERFORMANCE_HTML, rendered), rendered)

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
            'flex:0 1 clamp(220px,28vw,360px)!important',
            'width:clamp(220px,28vw,360px)!important',
            'max-width:360px',
            'sc-experiment-status,.sc-action-status,.action-status',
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

    def test_telemetry_cards_use_exact_three_row_semantics(self):
        from html.parser import HTMLParser

        class MeasurementParser(HTMLParser):
            def __init__(self):
                super().__init__()
                self.depth = 0
                self.active = None
                self.count = 0
                self.errors = []
                self.empty_details = []

            def handle_starttag(self, tag, attrs):
                values = dict(attrs)
                classes = set(values.get("class", "").split())
                if self.active is None and tag in {"div", "article"} and classes.intersection({"metric", "stat", "tile"}):
                    self.active = {
                        "tag": tag, "depth": self.depth + 1, "rows": [],
                        "detail_depth": None, "detail_text": [],
                    }
                elif self.active is not None and self.depth == self.active["depth"] and tag in {"small", "strong", "span"}:
                    self.active["rows"].append(tag)
                    if tag == "span":
                        self.active["detail_depth"] = self.depth + 1
                self.depth += 1

            def handle_data(self, data):
                if self.active is not None and self.active["detail_depth"] is not None:
                    self.active["detail_text"].append(data)

            def handle_endtag(self, tag):
                if (
                    self.active is not None
                    and tag == "span"
                    and self.active["detail_depth"] == self.depth
                ):
                    self.active["detail_depth"] = None
                self.depth -= 1
                if self.active and tag == self.active["tag"] and self.depth == self.active["depth"] - 1:
                    if self.active["rows"] != ["small", "strong", "span"]:
                        self.errors.append(self.active["rows"])
                    if not "".join(self.active["detail_text"]).strip():
                        self.empty_details.append(self.active["rows"])
                    self.count += 1
                    self.active = None

        pages = (
            *INLINE, PERFORMANCE_HTML,
            ROOT / "tools/labs/nav2_lab/planning/web/index.html",
            ROOT / "tools/labs/nav2_lab/tracking/web/index.html",
            ROOT / "tools/labs/nav2_lab/integration/web/index.html",
            ROOT / "tools/labs/mission_lab/web/index.html",
        )
        for path in pages:
            with self.subTest(path=str(path.relative_to(ROOT))):
                parser = MeasurementParser()
                parser.feed(path.read_text(encoding="utf-8"))
                self.assertGreater(parser.count, 0, f"No telemetry cards found in {path}")
                self.assertEqual(parser.errors, [], f"Non-canonical telemetry rows in {path}")
                self.assertEqual(
                    parser.empty_details, [],
                    f"Telemetry cards have hidden/empty span details in {path}",
                )

        js = (ROOT / "tools/labs/shared/lab_components.js").read_text(encoding="utf-8")
        css = (ROOT / "tools/labs/shared/lab_components.css").read_text(encoding="utf-8")
        self.assertIn("function normalizeMeasurement(metric)", js)
        self.assertIn("metric.replaceChildren(labelRow, valueRow, detail)", js)
        self.assertIn("grid-template-rows:auto auto minmax(14px,auto)", css)
        self.assertIn("> small:first-child", css)
        self.assertIn("> strong {", css)
        self.assertIn("> span {", css)

    def test_explanatory_copy_uses_explicit_description_paragraphs(self):
        from html.parser import HTMLParser

        class DescriptionParser(HTMLParser):
            def __init__(self):
                super().__init__()
                self.count = 0

            def handle_starttag(self, tag, attrs):
                classes = set(dict(attrs).get("class", "").split())
                if tag == "p" and "sc-description" in classes:
                    self.count += 1

        pages = (
            *INLINE, PERFORMANCE_HTML,
            ROOT / "tools/labs/nav2_lab/planning/web/index.html",
            ROOT / "tools/labs/nav2_lab/tracking/web/index.html",
            ROOT / "tools/labs/nav2_lab/integration/web/index.html",
            ROOT / "tools/labs/mission_lab/web/index.html",
        )
        for path in pages:
            with self.subTest(path=str(path.relative_to(ROOT))):
                parser = DescriptionParser()
                parser.feed(path.read_text(encoding="utf-8"))
                self.assertGreater(parser.count, 0, f"No explicit description paragraphs in {path}")

        js = (ROOT / "tools/labs/shared/lab_components.js").read_text(encoding="utf-8")
        self.assertIn("const paragraphizeDescription = node =>", js)
        self.assertIn(".phase-description", js)
        self.assertIn(".rpp-field-description", js)

    def test_section_tabs_are_twelve_equal_left_aligned_tracks(self):
        theme = (ROOT / "tools/labs/shared/lab_theme.css").read_text(encoding="utf-8")
        components = (ROOT / "tools/labs/shared/lab_components.css").read_text(encoding="utf-8")
        self.assertIn("grid-template-columns:repeat(12,minmax(0,1fr))", theme)
        self.assertIn("text-align:left", theme)
        self.assertIn("grid-template-columns:repeat(12,minmax(0,1fr))!important", components)
        self.assertIn("justify-content:flex-start!important", components)
        self.assertIn("text-align:left!important", components)
        self.assertIn("@media(max-width:900px)", components)
        self.assertIn("grid-template-columns:repeat(2,minmax(0,1fr))!important", components)

    def test_telemetry_tile_width_uses_original_responsive_grid(self):
        theme = (ROOT / "tools/labs/shared/lab_theme.css").read_text(encoding="utf-8")
        components = (ROOT / "tools/labs/shared/lab_components.css").read_text(encoding="utf-8")
        self.assertIn("body.sc-lab .sc-telemetry{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr))", theme)
        self.assertNotIn("Canonical telemetry layout: each desktop tile", components)
        self.assertNotIn("flex:0 0 calc(8.333333% - 11px)", components)

    def test_all_positioners_use_the_nav2_planner_viewport_and_pick_line_width(self):
        from html.parser import HTMLParser

        positioners = (
            ("tools/labs/lighting_lab/web/index.html", "courtmap"),
            ("tools/labs/camera_lab/web/index.html", "courtmap"),
            ("tools/labs/yolo_lab/web/index.html", "robotPoseMap"),
            ("tools/labs/nav2_lab/planning/web/index.html", "courtMap"),
            ("tools/labs/nav2_lab/integration/web/index.html", "courtMap"),
            ("tools/labs/mission_lab/web/index.html", "courtMap"),
        )

        class ViewportParser(HTMLParser):
            def __init__(self, target_id):
                super().__init__()
                self.target_id = target_id
                self.matches = []

            def handle_starttag(self, tag, attrs):
                values = dict(attrs)
                if tag == "svg" and values.get("id") == self.target_id:
                    self.matches.append(values)

        for relative, element_id in positioners:
            with self.subTest(path=relative):
                parser = ViewportParser(element_id)
                parser.feed((ROOT / relative).read_text(encoding="utf-8"))
                self.assertEqual(len(parser.matches), 1, relative)
                svg = parser.matches[0]
                self.assertEqual(svg.get("viewbox"), "40 45 680 340")
                self.assertEqual(svg.get("preserveaspectratio"), "xMidYMid meet")
                self.assertIn("sc-court-viewport", svg.get("class", "").split())

        components = (ROOT / "tools/labs/shared/lab_components.js").read_text(encoding="utf-8")
        css = (ROOT / "tools/labs/shared/lab_components.css").read_text(encoding="utf-8")
        self.assertIn("window.SCCourtMap?.VIEW_BOX", components)
        self.assertIn("aspect-ratio:2/1", css)
        lighting = (ROOT / "tools/labs/lighting_lab/web/index.html").read_text(encoding="utf-8")
        shared_court = (ROOT / "tools/labs/shared/court_map.js").read_text(encoding="utf-8")
        frontend = (ROOT / "tools/labs/docs/FRONTEND.md").read_text(encoding="utf-8")
        self.assertIn('<script src="/court-map.js"></script>', lighting)
        self.assertIn('<g id="courtSurface"></g>', lighting)
        self.assertIn('SCCourtMap.drawSurface($("courtSurface")', lighting)
        self.assertIn("SCCourtMap.drawPoseMarker(", lighting)
        camera = (ROOT / "tools/labs/camera_lab/web/index.html").read_text(encoding="utf-8")
        camera_api = (ROOT / "tools/labs/camera_lab/backend/http_api.py").read_text(encoding="utf-8")
        self.assertIn('<script src="/court-map.js"></script>', camera)
        self.assertIn('<g id="courtSurface"></g>', camera)
        self.assertIn('<g id="robotPose"></g>', camera)
        self.assertIn('window.SCCourtMap.drawSurface($("courtSurface")', camera)
        self.assertIn('window.SCCourtMap.drawPoseMarker(', camera)
        yolo = (ROOT / "tools/labs/yolo_lab/web/index.html").read_text(encoding="utf-8")
        yolo_api = (ROOT / "tools/labs/yolo_lab/backend/http_api.py").read_text(encoding="utf-8")
        self.assertIn('<script src="/court-map.js"></script>', yolo)
        self.assertIn('<g id="courtSurface"></g>', yolo)
        self.assertIn('<g id="robotPose"></g>', yolo)
        self.assertIn('window.SCCourtMap.drawSurface($("courtSurface")', yolo)
        self.assertIn('window.SCCourtMap.drawPoseMarker(', yolo)
        self.assertIn('if route == "/court-map.js":', yolo_api)
        self.assertIn("body.sc-camera > .sc-actionbar .sc-experiment-status", camera)
        self.assertIn("flex:0 1 24%!important", camera)
        self.assertIn("body.sc-camera main.sc-content .tag-layout.sc-camera-tag-workspace", camera)
        self.assertIn("grid-template-columns:repeat(2,minmax(0,1fr))", camera)
        layout = (ROOT / "tools/labs/shared/lab_layout.js").read_text(encoding="utf-8")
        self.assertIn("sc-camera-tag-view-row", layout)
        self.assertIn("splitAt(left,marker,'Robot positioner')", layout)
        self.assertIn('elif route == "/court-map.js":', camera_api)
        self.assertIn("COURT_MAP_JS.read_bytes()", camera_api)
        self.assertIn("body.sc-camera main.sc-content .sc-camera-grid", camera)
        self.assertIn("grid-template-columns:repeat(3,minmax(0,1fr))", camera)
        for color in ("#152b36", "#456477", "#203e46", "#9bb7c7",
                      "#91a6b5", "#f2ca36", "#318fe8"):
            self.assertIn(color, shared_court)
            self.assertIn(color, frontend)
        planner = (ROOT / "tools/labs/nav2_lab/planning/web/app.js").read_text(encoding="utf-8")
        self.assertIn("const COURT_PICK_LINE_WIDTH=2;", planner)
        self.assertEqual(planner.count("'stroke-width':COURT_PICK_LINE_WIDTH"), 4)

    def test_lighting_yaml_and_simulation_actions_use_shared_actionbar(self):
        layout = (ROOT / "tools/labs/shared/lab_layout.js").read_text(encoding="utf-8")
        for control in (
            "['start-simulation','Start Sim']",
            "['stop-simulation','Stop Sim']",
            "['load-lab-config','Load YAML']",
            "['update-lab-config','Save YAML']",
        ):
            with self.subTest(control=control):
                self.assertIn(control, layout)
        self.assertIn("if(/^(Stop|Cancel)/.test(label))", layout)

    def test_existing_html_control_ids_remain_unique(self):
        for path in (*INLINE, PERFORMANCE_HTML):
            with self.subTest(path=str(path.relative_to(ROOT))):
                ids = re.findall(r'\bid="([^"]+)"', path.read_text())
                self.assertGreater(len(ids), 20)
                self.assertEqual(len(ids), len(set(ids)))


if __name__ == '__main__':
    unittest.main()
