"""Protect already adopted message surfaces; partial native routing stays review-only."""
import json
import unittest
from html.parser import HTMLParser
from pathlib import Path

LABS = Path(__file__).resolve().parents[1]
PAGES = json.loads(Path(__file__).with_name("contract_registry.json").read_text())["pages"]


class PageSurface(HTMLParser):
    def __init__(self):
        super().__init__()
        self.body = {}
        self.footers = []

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if tag == "body":
            self.body = attrs
        elif tag == "footer":
            self.footers.append(set(attrs.get("class", "").split()))


class MessageRoutingTests(unittest.TestCase):
    def test_adopted_shared_message_modes_are_preserved(self):
        for page in PAGES:
            if page["messages"] not in {"shared", "performance"}:
                continue
            with self.subTest(page=page["key"]):
                surface = PageSurface()
                surface.feed((LABS / page["html"]).read_text(encoding="utf-8"))
                self.assertEqual(surface.body.get("data-sc-message-prototype"),
                                 page["messages"])

    def test_retired_hub_toolbar_is_not_authored(self):
        for page in PAGES:
            with self.subTest(page=page["key"]):
                surface = PageSurface()
                surface.feed((LABS / page["html"]).read_text(encoding="utf-8"))
                self.assertFalse(any("sc-hub-toolbar" in classes for classes in surface.footers))

    def test_native_experiment_slots_keep_context_outside_footer(self):
        for page in ("nav2_lab/planning", "nav2_lab/tracking", "nav2_lab/integration", "mission_lab"):
            with self.subTest(page=page):
                html = (LABS / page / "web/index.html").read_text(encoding="utf-8")
                footer = html.split('<footer class="actionbar sc-actionbar">', 1)[1].split("</footer>", 1)[0]
                self.assertIn('class="sc-experiment-heading"', footer)
                self.assertIn('class="sc-experiment-detail"', footer)
                self.assertIn('No active experiment', footer)
                if page.endswith("/planning"):
                    self.assertNotIn('id="publish-state"', footer)
                    self.assertIn('id="publish-state"', html)
                if page.endswith("/tracking"):
                    self.assertNotIn('id="inspected-group-context"', footer)
                    self.assertIn('id="inspected-group-context"', html)
                if page.endswith("/integration"):
                    self.assertNotIn('id="comparison-context"', footer)
                    self.assertIn('id="comparison-context"', html)
