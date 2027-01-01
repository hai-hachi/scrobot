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

    def test_hub_toolbar_does_not_own_experiment_status(self):
        hub = next(page for page in PAGES if page["key"] == "hub")
        surface = PageSurface()
        surface.feed((LABS / hub["html"]).read_text(encoding="utf-8"))
        self.assertTrue(any("sc-hub-toolbar" in classes for classes in surface.footers))
        self.assertFalse(any("sc-actionbar" in classes for classes in surface.footers))
