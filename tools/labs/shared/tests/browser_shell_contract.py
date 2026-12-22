#!/usr/bin/env python3
"""Browser contract for the canonical shell used by standalone lab dashboards."""
from __future__ import annotations

import re
from pathlib import Path

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[4]
PAGES = (
    ("lighting", "tools/labs/lighting_lab/web/index.html"),
    ("camera", "tools/labs/camera_lab/web/index.html"),
    ("mobility", "tools/labs/mobility_lab/web/index.html"),
    ("odometry", "tools/labs/odometry_lab/web/dashboard.html"),
    ("yolo", "tools/labs/yolo_lab/web/index.html"),
    ("mesh", "tools/labs/mesh_lab/web/index.html"),
    ("performance", "tools/labs/performance_lab/web/index.html"),
)

LAYOUT_SCRIPT = re.compile(
    r'<script id="scrobot-layout" data-lab="([^"]+)">\s*([\s\S]*?)</script>',
    re.IGNORECASE,
)
ANY_SCRIPT = re.compile(r"<script\b[^>]*>[\s\S]*?</script>", re.IGNORECASE)


def fixture(path: str) -> str:
    source = (ROOT / path).read_text(encoding="utf-8")
    match = LAYOUT_SCRIPT.search(source)
    if not match:
        raise AssertionError(f"{path}: generated layout adapter is missing")
    lab, layout_js = match.groups()
    source = ANY_SCRIPT.sub("", source)
    script = f'<script data-lab="{lab}">\n{layout_js}\n</script>'
    if source.count("</body>") != 1:
        raise AssertionError(f"{path}: expected one closing body tag")
    return source.replace("</body>", script + "\n</body>")


def run() -> None:
    with sync_playwright() as pw:
        browser = pw.chromium.launch(headless=True, args=["--no-sandbox"])
        try:
            for lab, path in PAGES:
                page = browser.new_page(viewport={"width": 1920, "height": 1080})
                errors: list[str] = []
                page.on("pageerror", lambda error: errors.append(str(error)))
                page.route("**/*", lambda route: route.abort())
                page.set_content(fixture(path), wait_until="domcontentloaded")
                page.wait_for_function(
                    "() => document.body.dataset.scLayout === 'nav2-v1'",
                    timeout=5000,
                )
                assert page.locator("body > .sc-masthead").count() == 1, lab
                assert page.locator("body > .sc-shell").count() == 1, lab
                assert page.locator("body > .sc-actionbar").count() == 1, lab
                assert page.locator("body > footer:not(.sc-actionbar)").count() == 0, (
                    lab, "legacy footer leaked outside the shell"
                )
                assert page.locator("body > header:not(.sc-masthead)").count() == 0, (
                    lab, "legacy masthead leaked outside the shell"
                )
                assert page.locator("body > .sc-shell > main.sc-content").count() == 1, lab
                assert page.locator("main.sc-content.content").count() == 0, lab
                assert page.locator("body > .sc-shell > header").count() == 0, (
                    lab, "legacy masthead remains inside the shell"
                )
                assert page.locator("body > .sc-shell > footer").count() == 0, (
                    lab, "footer is nested inside the shell"
                )
                assert page.locator(
                    "main.sc-content > .content"
                ).count() == 0, (lab, "nested .content wrapper")
                assert page.locator("main.sc-content.shell").count() == 0, lab
                assert page.locator("main.sc-content.wrap").count() == 0, lab
                assert not errors, (lab, errors)
                print(f"{lab}: canonical shell passed", flush=True)
                page.close()
        finally:
            browser.close()


if __name__ == "__main__":
    run()
