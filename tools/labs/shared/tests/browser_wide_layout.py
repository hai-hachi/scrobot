#!/usr/bin/env python3
"""Offline fluid-width DOM check for Hub and Nav2 at 2K; never starts ROS."""
from __future__ import annotations
import argparse
from pathlib import Path
import re

ROOT=Path(__file__).resolve().parents[4]
TARGETS={
    "hub":("tools/labs/lab_hub/web/index.html",{
        "/style.css":"tools/labs/lab_hub/web/style.css",
        "/lab-components.css":"tools/labs/shared/lab_components.css",
    }),
    "planner":("tools/labs/nav2_lab/planning/web/index.html",{
        "/style.css":"tools/labs/nav2_lab/planning/web/style.css",
        "/lab-components.css":"tools/labs/shared/lab_components.css",
    }),
    "tracker":("tools/labs/nav2_lab/tracking/web/index.html",{
        "/style.css":"tools/labs/nav2_lab/planning/web/style.css",
        "/tracker/style.css":"tools/labs/nav2_lab/tracking/web/style.css",
        "/lab-components.css":"tools/labs/shared/lab_components.css",
    }),
    "integration":("tools/labs/nav2_lab/integration/web/index.html",{
        "/style.css":"tools/labs/nav2_lab/planning/web/style.css",
        "/integration/style.css":"tools/labs/nav2_lab/integration/web/style.css",
        "/lab-components.css":"tools/labs/shared/lab_components.css",
    }),
}
WIDTHS=(2560,1920,1440)


def page_html(name):
    index,css=TARGETS[name]
    html=(ROOT/index).read_text(encoding="utf-8")
    html=re.sub(r"<script\b[^>]*>[\s\S]*?</script>", "",html,flags=re.I)
    def inline(match):
        href=match.group(1)
        if href not in css:
            raise AssertionError(f"Unexpected stylesheet: {name} {href}")
        return "<style>\n"+(ROOT/css[href]).read_text(encoding="utf-8")+"\n</style>"
    html=re.sub(r'<link[^>]*rel="stylesheet"[^>]*href="([^"]+)"[^>]*>',inline,html,flags=re.I)
    return html


GEOMETRY="""() => {
 const main=document.querySelector('main');
 const content=main.querySelector('.content');
 const footer=document.querySelector('footer.actionbar');
 const bounds=e=>{const b=e.getBoundingClientRect();return {left:b.left,right:b.right,width:b.width}};
 return {main:bounds(main),content:bounds(content),footer:bounds(footer),
         scrollWidth:document.documentElement.scrollWidth};
}"""


def run(screenshots=None):
    from playwright.sync_api import sync_playwright
    with sync_playwright() as pw:
        browser=pw.chromium.launch(headless=True,args=["--no-sandbox"])
        try:
            for name in TARGETS:
                for width in WIDTHS:
                    page=browser.new_page(viewport={"width":width,"height":1440})
                    page.route("**/*",lambda route:route.abort())
                    page.set_content(page_html(name),wait_until="domcontentloaded")
                    result=page.evaluate(GEOMETRY)
                    main=result["main"]["width"]
                    content=result["content"]["width"]
                    footer=result["footer"]["width"]
                    assert content>=main*.98,(name,width,result)
                    assert footer>=main*.93,(name,width,result)
                    assert result["scrollWidth"]<=width+2,(name,width,result)
                    if screenshots is not None and width==2560:
                        page.screenshot(path=str(screenshots/f"{name}-2560.png"),full_page=False)
                    page.close()
                    print(f"{name} {width}px: main={main:.0f}, content={content:.0f}, bar={footer:.0f}",flush=True)
        finally:
            browser.close()


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--screenshots",type=Path)
    args=parser.parse_args()
    if args.screenshots: args.screenshots.mkdir(parents=True,exist_ok=True)
    run(args.screenshots)
