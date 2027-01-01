#!/usr/bin/env python3
"""Offline fluid-width and Mission-vs-Nav2 spacing checks; never starts ROS."""
from __future__ import annotations
import argparse
from pathlib import Path
import re

ROOT=Path(__file__).resolve().parents[4]
TARGETS={
    "planner":("tools/labs/nav2_lab/planning/web/index.html",{
        "/style.css":"tools/labs/nav2_lab/planning/web/style.css",
        "/lab-components.css":"tools/labs/shared/lab_components.css",
        "/lab-theme.css":"tools/labs/shared/lab_theme.css",
    }),
    "mission":("tools/labs/mission_lab/web/index.html",{
        "/style.css":"tools/labs/nav2_lab/planning/web/style.css",
        "/mission-style.css":"tools/labs/mission_lab/web/style.css",
        "/lab-components.css":"tools/labs/shared/lab_components.css",
        "/lab-theme.css":"tools/labs/shared/lab_theme.css",
    }),
    "tracker":("tools/labs/nav2_lab/tracking/web/index.html",{
        "/style.css":"tools/labs/nav2_lab/planning/web/style.css",
        "/tracker/style.css":"tools/labs/nav2_lab/tracking/web/style.css",
        "/lab-components.css":"tools/labs/shared/lab_components.css",
        "/lab-theme.css":"tools/labs/shared/lab_theme.css",
    }),
    "integration":("tools/labs/nav2_lab/integration/web/index.html",{
        "/style.css":"tools/labs/nav2_lab/planning/web/style.css",
        "/integration/style.css":"tools/labs/nav2_lab/integration/web/style.css",
        "/lab-components.css":"tools/labs/shared/lab_components.css",
        "/lab-theme.css":"tools/labs/shared/lab_theme.css",
    }),
}
WIDTHS=(2560,1920,1440,1024,768,390)
MISSION_VIEWPORTS=((2560,1440),(1920,1080))


def page_html(name):
    index,css=TARGETS[name]
    html=(ROOT/index).read_text(encoding="utf-8")
    html=re.sub(r"<script\b[^>]*>[\s\S]*?</script>", "",html,flags=re.I)
    if name == "planner":
        # Planner now authors its direct-child masthead in the source HTML.
        html=html.replace('<body class="planner-lab">','<body class="planner-lab sc-nav2-masthead">',1)
    def inline(match):
        href=match.group(1)
        if href not in css:
            raise AssertionError(f"Unexpected stylesheet: {name} {href}")
        return "<style>\n"+(ROOT/css[href]).read_text(encoding="utf-8")+"\n</style>"
    html=re.sub(r'<link[^>]*rel="stylesheet"[^>]*href="([^"]+)"[^>]*>',inline,html,flags=re.I)
    return html


GEOMETRY="""() => {
 const main=document.querySelector('main');
 const content=main;
 const footer=document.querySelector('body > footer.sc-actionbar');
 const bounds=e=>{const b=e.getBoundingClientRect();return {left:b.left,right:b.right,width:b.width}};
 return {main:bounds(main),content:bounds(content),footer:bounds(footer),
         scrollWidth:document.documentElement.scrollWidth};
}"""
SPACING_SELECTORS=(
    "main.sc-content",
    ".hero",
    ".planner-live-metrics",
    ".planner-live-metrics .metric",
    ".section-tabs",
    ".section-tabs .tab",
    "#scene-panel",
    "#scene-panel>.between",
    "#scene-panel .scene-layout",
    "#scene-panel .scene-controls",
    "#scene-panel .scene-controls>.scene-subsection:first-child",
    "#scene-panel .scene-map",
    "#courtMap",
    "#scene-panel .legend",
    ".sc-actionbar",
    ".sc-actionbar .actions",
    ".sc-actionbar .btn",
)
SPACING_PROPERTIES=(
    "paddingTop","paddingRight","paddingBottom","paddingLeft",
    "marginTop","marginRight","marginBottom","marginLeft",
    "gap","rowGap","columnGap","borderRadius",
)
SPACING_SNAPSHOT="""data => {
 const {selectors,properties}=data;
 const result={};
 for(const selector of selectors){
   const element=document.querySelector(selector);
   if(!element){result[selector]=null;continue;}
   const style=getComputedStyle(element);
   result[selector]=Object.fromEntries(properties.map(name=>[name,style[name]]));
 }
 return result;
}"""

def audit_spacing(browser,width,height):
    pages={}
    try:
        for name in ("planner","mission"):
            page=browser.new_page(viewport={"width":width,"height":height})
            page.route("**/*",lambda route:route.abort())
            page.set_content(page_html(name),wait_until="domcontentloaded")
            pages[name]=page
        expected_top="12px" if width<=900 else "24px"
        for name,page in pages.items():
            shell=page.locator("body > .sc-shell")
            workspace=page.locator("body > .sc-shell > main.sc-content")
            assert shell.count()==1,(name,width,"expected one canonical shell")
            assert workspace.count()==1,(name,width,"expected one canonical main workspace")
            assert page.locator("main.sc-content > .content").count()==0,(name,width,"nested content wrapper remains")
            footer_selector="body > footer.sc-actionbar"
            assert page.locator(footer_selector).count()==1,(name,width,"footer must be a direct body child")
            assert page.locator("main.sc-content > footer.sc-actionbar").count()==0,(name,width,"footer nested in main")
            top_target=page.locator("main.sc-content")
            top=top_target.evaluate("e=>getComputedStyle(e).paddingTop")
            assert top==expected_top,(name,width,"workspace top inset",top,expected_top)
        payload={"selectors":list(SPACING_SELECTORS),
                 "properties":list(SPACING_PROPERTIES)}
        reference=pages["planner"].evaluate(SPACING_SNAPSHOT,payload)
        mission=pages["mission"].evaluate(SPACING_SNAPSHOT,payload)
        for selector in SPACING_SELECTORS:
            assert reference[selector] is not None,(width,"Nav2 missing",selector)
            assert mission[selector] is not None,(width,"Mission missing",selector)
            comparable=SPACING_PROPERTIES
            if selector==".sc-actionbar .actions":
                # Its auto margin absorbs available row width; used pixels
                # naturally differ because Mission has a wider status region.
                comparable=tuple(name for name in SPACING_PROPERTIES
                                 if not name.startswith("margin"))
            for name in comparable:
                assert mission[selector][name]==reference[selector][name],(
                    "Mission/Nav2 spacing mismatch",width,selector,name,
                    reference[selector][name],mission[selector][name])
        if width<=720:
            for name,page in pages.items():
                gutter=page.locator("main.sc-content").evaluate(
                    "e=>({left:getComputedStyle(e).paddingLeft,right:getComputedStyle(e).paddingRight})")
                assert gutter=={"left":"12px","right":"12px"},(name,width,gutter)
        caption=pages["mission"].locator("#scene-panel>.fineprint").evaluate(
            "e=>({top:getComputedStyle(e).marginTop,bottom:getComputedStyle(e).marginBottom,padding:getComputedStyle(e).padding})")
        assert caption=={"top":"8px","bottom":"8px","padding":"0px"},(width,caption)
        print(f"Mission/Planner spacing matched at {width}px",flush=True)
    finally:
        for page in pages.values():
            page.close()


def audit_native_controls(page,name,width):
    # Check authored ordinary controls, including buttons in inactive panes
    # and disabled controls. Icon-only plot controls are not action variants.
    colors=page.locator('button.btn, button[data-sc-action-group], button.outline').evaluate_all(
        """buttons=>buttons.map(button=>[button.id,button.textContent.trim(),getComputedStyle(button).backgroundColor])""")
    assert colors,(name,width,"No ordinary controls found")
    for control,label,color in colors:
        assert color!="rgba(0, 0, 0, 0)" and color!="transparent",(name,width,control,label,color)

    if name not in ("planner","integration"):
        return
    # Diagnostics must be separated from the preceding visible workspace
    # card on both setup and experiments, even when the last card has no margin.
    views=".planner-view" if name=="planner" else ".view"
    result=page.evaluate("""selector=>{
      const diagnostics=document.querySelector('main.sc-content > .run-diagnostics');
      const views=[...diagnostics.parentElement.querySelectorAll(':scope > '+selector)];
      const initial=views.map(view=>view.hidden);
      const gaps=views.map(active=>{
        views.forEach(view=>view.hidden=view!==active);
        const cards=[...active.querySelectorAll('.panel')].filter(
          card=>card.getClientRects().length && !card.closest('[hidden]'));
        const bottom=Math.max(...cards.map(card=>card.getBoundingClientRect().bottom));
        return {view:active.id,gap:diagnostics.getBoundingClientRect().top-bottom};
      });
      views.forEach((view,i)=>view.hidden=initial[i]);
      return gaps;
    }""",views)
    assert len(result)==2,(name,width,result)
    for item in result:
        assert item["gap"]>=11.5,(name,width,"Diagnostics card gutter",item)


def audit_integration_court(page):
    # Execute the actual Integration frontend with reads held pending.
    # No server, ROS process, simulation, or write request is involved.
    # Evaluate a function that returns undefined, not the assigned fetch
    # function: Playwright would invoke that function and await its pending promise.
    page.evaluate("() => { window.fetch = () => new Promise(() => {}); }")
    page.add_script_tag(content=(ROOT/"tools/labs/shared/court_map.js").read_text(encoding="utf-8"))
    page.add_script_tag(content=(ROOT/"tools/labs/nav2_lab/integration/web/app.js").read_text(encoding="utf-8"))
    markers=page.evaluate("""()=>{
      drawCourt();
      return [...document.querySelectorAll('#courtSurface ellipse[fill="#f2ca36"]')].map(node=>
        Object.fromEntries(['cx','cy','rx','ry','stroke','stroke-width'].map(key=>[key,node.getAttribute(key)])));
    }""")
    assert len(markers)==2,markers
    for marker,world_y in zip(markers,(-3.05,3.05)):
        expected={"cx":380,"cy":215-340*world_y/12,"rx":0.025*680/21,"ry":0.025*340/12}
        for key,value in expected.items():
            assert abs(float(marker[key])-value)<1e-8,(key,marker,expected)
        assert marker["stroke"]=="none" and marker["stroke-width"]=="0",marker



def run(screenshots=None):
    from playwright.sync_api import sync_playwright
    with sync_playwright() as pw:
        browser=pw.chromium.launch(headless=True,args=["--no-sandbox"])
        try:
            for width,height in MISSION_VIEWPORTS:
                audit_spacing(browser,width,height)
            for name in TARGETS:
                target_viewports=MISSION_VIEWPORTS if name=="mission" else tuple((width,1440) for width in WIDTHS)
                for width,height in target_viewports:
                    page=browser.new_page(viewport={"width":width,"height":height})
                    page.route("**/*",lambda route:route.abort())
                    page.set_content(page_html(name),wait_until="domcontentloaded")
                    result=page.evaluate(GEOMETRY)
                    main=result["main"]["width"]
                    content=result["content"]["width"]
                    footer=result["footer"]["width"]
                    assert content>=main*.98,(name,width,result)
                    assert footer>=main*.93,(name,width,result)
                    assert result["scrollWidth"]<=width+2,(name,width,result)
                    bar=page.locator("body > footer.sc-actionbar").evaluate("""e=>{
                      const status=e.querySelector('.sc-experiment-status,.sc-action-status,.action-status');
                      return {height:e.getBoundingClientRect().height,
                        statusHeight:status?.getBoundingClientRect().height ?? 0,
                        left:e.getBoundingClientRect().left,
                        right:e.getBoundingClientRect().right};
                    }""")
                    if width>900:
                        assert bar["height"]==64,(name,width,"desktop action bar",bar)
                    else:
                        assert bar["height"]>=90,(name,width,"narrow action bar",bar)
                    assert bar["statusHeight"]==36,(name,width,"fixed status slot",bar)
                    assert bar["left"]==0 and bar["right"]>=width-1,(name,width,"full-width action bar",bar)
                    audit_native_controls(page,name,width)
                    if name=="integration" and width==1920:
                        audit_integration_court(page)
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
