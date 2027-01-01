#!/usr/bin/env python3
"""Offline Chromium checks for all seven lab layouts, using their original scripts.

No ROS server is started. fetch is intercepted before application code runs;
only the RTF read gets a response. Other reads remain pending, and any write
request makes the check fail. These are layout/DOM tests, not simulation tests.

    python3 tools/labs/shared/browser_layout_check.py --screenshots /tmp/lab-layout

Requires the development-only Playwright package and a Chromium installation.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import os
from pathlib import Path
import re
import shutil

ROOT = Path(__file__).resolve().parents[3]
LAB_ROOT = ROOT / "tools" / "labs"
LABS = ("lighting", "camera", "mobility", "odometry", "yolo", "mesh", "performance")
# Mesh and Camera intentionally combine their former section tabs into
# one responsive workspace. Other standalone labs retain shared section tabs.
SINGLE_WORKSPACE_LABS = frozenset({"camera", "mesh"})
WIDTHS = (2560, 1920, 1440, 1024, 768, 390)
STUB = """<script>
window.__layoutRequests=[];window.__layoutReady=null;window.__layoutOriginal=[];
window.fetch=(url,options={})=>{
  window.__layoutRequests.push({url:String(url),method:options.method||'GET'});
  if(String(url)==='/api/sim-speed')return Promise.resolve({ok:true,
    json:async()=>({max_rtf:0.25,running:false})});
  return new Promise(()=>{});
};
window.setInterval=()=>0;
document.addEventListener('DOMContentLoaded',()=>{
  window.__layoutOriginal=[...document.querySelectorAll('[id]')].map(n=>[n.id,n,n.onclick]);
});
document.addEventListener('scrobot:layout-ready',e=>window.__layoutReady=e.detail);
</script>"""


def source_page(lab: str) -> str:
    path = LAB_ROOT / (lab + "_lab") / (
        "web/index.html" if lab == "performance" else "index.html")
    html = path.read_text(encoding="utf-8")
    if lab == "lighting":
        # Lighting serves the same shared NAV2 court renderer at /court-map.js.
        # Inline that exact source for this fully offline set_content harness.
        court_source = (LAB_ROOT / "shared/court_map.js").read_text(encoding="utf-8")
        external = '<script src="/court-map.js"></script>'
        if html.count(external) != 1:
            raise AssertionError("Lighting page must load one shared court-map.js asset")
        html = html.replace(external, "<script>" + court_source + "</script>")
    if lab == "performance":
        html = html.replace('<link rel="stylesheet" href="/style.css">',
                            '<style>' + (path.parent / 'style.css').read_text() + '</style>')
        # Preserve defer ordering: the original script runs once the DOM exists.
        html = re.sub(r'<script[^>]*src="/app.js"[^>]*></script>', '', html)
        html = html.replace('<!-- SCROBOT_LAB_LAYOUT_BEGIN -->',
                            '<script>' + (path.parent / 'app.js').read_text() +
                            '</script>\n<!-- SCROBOT_LAB_LAYOUT_BEGIN -->')
    return html.replace('</head>', STUB + '</head>')


def offline_state(page, lab: str) -> None:
    """Exercise real chart renderers with an explicitly stopped, empty test state."""
    if lab not in {"mobility", "odometry"}:
        return
    path = LAB_ROOT / (lab + "_lab") / "core.py"
    spec = importlib.util.spec_from_file_location(lab + "_layout_fixture", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    page.evaluate("state => display(state)", {
        "settings": module.DEFAULTS,
        "gazebo_alive": False, "controller_ready": False,
        "stage": "idle", "state": "idle", "ready": False,
        "sim_time": 0, "trajectory": {}, "reference": [], "samples": [],
    })


MEASURE = """() => {
 const visible=e=>!!(e.getClientRects().length && getComputedStyle(e).display!=='none');
 const ids=[...document.querySelectorAll('[id]')].map(e=>e.id);
 const missing=window.__layoutOriginal.filter(([id,n,handler])=>
   document.getElementById(id)!==n || n.onclick!==handler).map(([id])=>id);
 const horizontalScrollers=[...document.querySelectorAll('.yolo-compare-metrics-scroll')]
   .filter(visible).map(e=>{
     const b=e.getBoundingClientRect();
     return {left:b.left,right:b.right,top:b.top,bottom:b.bottom,width:b.width,height:b.height,
       clientWidth:e.clientWidth,scrollWidth:e.scrollWidth,overflowX:getComputedStyle(e).overflowX};
   });
 const containedByHorizontalScroller=e=>{
   let parent=e.parentElement;
   while(parent&&parent!==document.body){
     const style=getComputedStyle(parent);
     if(['auto','scroll'].includes(style.overflowX)&&parent.scrollWidth>parent.clientWidth+1)return true;
     parent=parent.parentElement;
   }
   return false;
 };
 const out=[...document.querySelectorAll('.sc-card,.sc-grid,.sc-masthead,.sc-section-tabs,.sc-telemetry')]
   .filter(visible).filter(e=>!containedByHorizontalScroller(e))
   .filter(e=>{const b=e.getBoundingClientRect();return b.left<-.5||b.right>innerWidth+.5;})
   .map(e=>e.id||e.className);
 const overlaps=[];
 for(const g of document.querySelectorAll('.sc-grid,.sc-light-feeds,.sc-section-tabs,.sc-telemetry')){
   const children=[...g.children].filter(visible);
   for(let i=0;i<children.length;i++)for(let j=i+1;j<children.length;j++){
     const a=children[i].getBoundingClientRect(),b=children[j].getBoundingClientRect();
     if(Math.min(a.right,b.right)-Math.max(a.left,b.left)>1 &&
        Math.min(a.bottom,b.bottom)-Math.max(a.top,b.top)>1)
       overlaps.push([children[i].id||children[i].className,children[j].id||children[j].className]);
   }
 }
 const paneTabs=[...document.querySelectorAll('.sc-section-tabs button')];
 const selected=paneTabs.filter(b=>b.getAttribute('aria-selected')==='true');
 const card=[...document.querySelectorAll('.sc-card:not(.sc-unboxed):not(.sc-log-content)')].find(visible);
 const c=card&&getComputedStyle(card);
 const rect=e=>{const r=e.getBoundingClientRect();return {left:r.left,top:r.top,right:r.right,bottom:r.bottom,width:r.width,height:r.height};};
 const viewRow=document.querySelector('.sc-camera-tag-view-row');
 const viewPose=viewRow?.querySelector('.sc-tag-pose'),viewPreview=viewRow?.querySelector('.sc-tag-preview');
 const cameraCardIds=['tagGeometryCard','cameraSettingsCard','imageCard','cpuCard'];
 const cameraCards=cameraCardIds.map(id=>{const e=document.getElementById(id);return e?rect(e):null;});
 const cameraCardOrder=cameraCardIds.map(id=>{const e=document.getElementById(id);return e?Number(getComputedStyle(e).order):0;});
 const cameraFields=document.querySelector('#cameraSettingsCard .sc-fields-two');
 const cameraSettingsColumns=cameraFields?getComputedStyle(cameraFields).gridTemplateColumns.split(' ').length:0;
 const cpuTables=[...document.querySelectorAll('#cpuCard .sc-cpu-table')].map(rect);
 const poseFields=document.querySelector('.sc-tag-pose .sc-pose-fields');
 const alignments=document.querySelector('.sc-tag-pose .sc-tag-alignments');
 const poseFieldColumns=poseFields?getComputedStyle(poseFields).gridTemplateColumns.split(' ').length:0;
 const alignmentColumns=alignments?getComputedStyle(alignments).gridTemplateColumns.split(' ').length:0;
 const alignmentButtons=alignments?[...alignments.querySelectorAll('button[data-tag-id]')].length:0;
 const sweepResults=document.querySelector('.sc-sweep-results');
 const sweepCharts=sweepResults?.querySelector('#tagCharts');
 const sweepTable=sweepResults?.querySelector(':scope > .scroll');
 const sweepResultLayout=sweepResults?getComputedStyle(sweepResults).gridTemplateColumns.split(' ').length:0;
 const experimentStatus=document.querySelector('.sc-actionbar .sc-experiment-status');
 const actionGroups=document.querySelector('.sc-actionbar .sc-action-groups');
 return {ready:window.__layoutReady,missing,duplicates:ids.length-new Set(ids).size,
   overflow:out,overlaps,horizontalScrollers,scrollWidth:document.documentElement.scrollWidth,
   cameraTagRow:viewPose&&viewPreview?{pose:rect(viewPose),preview:rect(viewPreview)}:null,
   cameraCards,cameraCardOrder,cameraSettingsColumns,cpuTables,
   poseFieldColumns,alignmentColumns,alignmentButtons,
   sweepResultLayout,sweepCharts:sweepCharts?rect(sweepCharts):null,
   sweepTable:sweepTable?rect(sweepTable):null,
   actionBarParts:experimentStatus&&actionGroups?{status:rect(experimentStatus),actions:rect(actionGroups)}:null,
   footerHeight:document.querySelector('.sc-actionbar').getBoundingClientRect().height,
   mainWidth:document.querySelector('main.sc-content').getBoundingClientRect().width,
   contentBottomPadding:parseFloat(getComputedStyle(document.querySelector('main')).paddingBottom),
   writes:window.__layoutRequests.filter(x=>x.method!=='GET'),
   selectedTabs:selected.length,
   card:c?{background:c.backgroundColor,border:c.borderColor,radius:c.borderRadius,padding:c.padding}:null,
   inputs:[...document.querySelectorAll('input:not([type=hidden]),select,textarea')]
     .filter(e=>e.id).map(e=>[e.id,e.value,e.checked])};
}"""


def run(labs, screenshots=None, chromium=None):
    from playwright.sync_api import sync_playwright
    records = []
    with sync_playwright() as p:
        executable = chromium or os.environ.get("SCROBOT_CHROMIUM") or shutil.which("chromium")
        kwargs = {"headless": True, "args": ["--no-sandbox"]}
        if executable:
            kwargs["executable_path"] = executable
        browser = p.chromium.launch(**kwargs)
        for lab in labs:
            for width in WIDTHS:
                page = browser.new_page(viewport={"width": width, "height": 1000})
                page.set_default_timeout(5000)
                errors = []
                page.on("pageerror", lambda err: errors.append(str(err)))
                page.on("console", lambda msg: errors.append(msg.text)
                        if msg.type == "error" and "SCROBOT layout" in msg.text else None)
                # No external resource, service, image or telemetry can be contacted.
                page.route("**/*", lambda route: route.abort())
                page.set_content(source_page(lab), wait_until="domcontentloaded")
                page.wait_for_function("window.__layoutReady !== null")
                offline_state(page, lab)
                page.wait_for_timeout(50)
                initial_values = page.evaluate(MEASURE)["inputs"]
                tabs = page.locator('.sc-section-tabs > button')
                tab_count = tabs.count()
                if lab in SINGLE_WORKSPACE_LABS:
                    # Mesh deliberately places its three former tab panels in
                    # one responsive workspace, so verify that workspace once.
                    assert tab_count == 0, (lab, tab_count)
                    view_indices = (None,)
                else:
                    # Every other standalone lab must expose shared section tabs.
                    assert tab_count > 0, lab
                    view_indices = range(tab_count)

                for index in view_indices:
                    if index is not None:
                        tabs.nth(index).click()
                        page.mouse.move(0, 0)
                        page.wait_for_timeout(50)
                    result = page.evaluate(MEASURE)
                    result.update(
                        lab=lab,
                        width=width,
                        tab=tabs.nth(index).inner_text() if index is not None else "workspace",
                    )
                    result["input_values_preserved"] = initial_values == result.pop("inputs")
                    result["errors"] = errors.copy()
                    records.append(result)
                    if lab == "camera":
                        row = result["cameraTagRow"]
                        assert row is not None, result
                        if width > 820:
                            assert abs(row["pose"]["top"] - row["preview"]["top"]) <= 1, result
                            assert abs(row["pose"]["width"] - row["preview"]["width"]) <= 2, result
                        else:
                            assert row["preview"]["top"] >= row["pose"]["bottom"] - 1, result
                        if width > 820:
                            assert result["poseFieldColumns"] == 3, result
                            assert result["alignmentColumns"] == 4, result
                            assert result["alignmentButtons"] == 4, result
                        if width > 1400:
                            cards = result["cameraCards"]
                            assert all(cards), result
                            assert result["cameraCardOrder"] == [1, 2, 3, 4], result
                            widths = [card["width"] for card in cards]
                            heights = [card["height"] for card in cards]
                            assert abs(widths[0] - widths[1]) <= 2, result
                            assert abs(widths[2] - widths[3]) <= 2, result
                            assert abs(widths[2] - 3 * widths[0]) <= 5, result
                            assert max(heights) - min(heights) <= 1, result
                            assert result["cameraSettingsColumns"] == 2, result
                            assert len(result["cpuTables"]) == 2, result
                            assert abs(result["cpuTables"][0]["top"] -
                                       result["cpuTables"][1]["top"]) <= 1, result
                            assert result["sweepResultLayout"] == 2, result
                            charts = result["sweepCharts"]
                            table = result["sweepTable"]
                            assert charts and table, result
                            assert abs(charts["top"] - table["top"]) <= 1, result
                            assert charts["right"] <= table["left"] + 1, result
                            assert abs(charts["width"] - (4/3)*table["width"]) <= 4, result
                        elif width > 1400:
                            assert result["sweepResultLayout"] == 1, result
                        bar = result["actionBarParts"]
                        assert bar is not None, result
                        if width > 900:
                            assert bar["status"]["right"] <= bar["actions"]["left"] + 1, result
                        else:
                            assert bar["status"]["bottom"] <= bar["actions"]["top"] + 1, result
                    ownership = page.locator(".sc-actionbar button[data-sc-action-group]").evaluate_all(
                        """buttons => buttons.filter(b => b.getClientRects().length > 0).map(b => ({
                            id:b.id, declared:b.dataset.scActionGroup,
                            rendered:b.closest('.sc-action-cluster')?.dataset.scGroup
                        }))""")
                    assert ownership, (lab, width, "No explicit visible action controls")
                    assert all(b["declared"] == b["rendered"] for b in ownership), (lab, width, ownership)
                    colors = page.locator("button[data-sc-action-group], button.btn, button.outline").evaluate_all(
                        """buttons => buttons.filter(b => b.getClientRects().length > 0).map(b => ({
                            id:b.id, label:b.textContent.trim(), color:getComputedStyle(b).backgroundColor
                        }))""")
                    assert colors, (lab, width, "No ordinary visible buttons")
                    assert all(b["color"] not in {"transparent", "rgba(0, 0, 0, 0)"} for b in colors), (lab, width, colors)
                    if lab == "yolo":
                        config_colors = page.evaluate("""() => ['loadYoloYaml','saveYolo','publishModelButton'].map(id => {
                            const style = getComputedStyle(document.getElementById(id));
                            return [style.backgroundColor, style.borderTopColor];
                        })""")
                        assert all(color == config_colors[0] for color in config_colors), (lab, width, config_colors)
                    assert not errors, result
                    assert result["ready"] and not result["ready"]["missingIds"], result
                    assert not result["missing"] and not result["duplicates"], result
                    assert not result["overflow"] and not result["overlaps"], result
                    for scroller in result["horizontalScrollers"]:
                        assert scroller["left"] >= -0.5 and scroller["right"] <= width + 0.5, result
                        assert scroller["overflowX"] in {"auto", "scroll"}, result
                    assert result["scrollWidth"] <= width + 1, result
                    if width >= 1900:
                        assert result["mainWidth"] >= width - 2, result
                    assert result["contentBottomPadding"] >= result["footerHeight"] + 15, result
                    expected_selected_tabs = 0 if index is None else 1
                    assert result["selectedTabs"] == expected_selected_tabs and not result["writes"], result
                    assert result["input_values_preserved"], result
                    if result["card"]:
                        assert result["card"]["background"] == "rgb(21, 32, 43)", result
                        assert result["card"]["radius"] == "6px", result
                    if screenshots and width in {2560, 1440, 390} and index in {0, None}:
                        page.screenshot(path=str(screenshots / f"{lab}-{width}.png"))
                # Tabbed labs must also support standard keyboard navigation.
                if tab_count:
                    tabs.first.focus()
                    page.keyboard.press("End")
                    page.wait_for_timeout(50)
                    assert tabs.last.get_attribute("aria-selected") == "true", lab
                    page.keyboard.press("Home")
                    page.wait_for_timeout(50)
                    assert tabs.first.get_attribute("aria-selected") == "true", lab
                page.close()
            navigation = "single workspace" if lab in SINGLE_WORKSPACE_LABS else "all tabs and keyboard navigation"
            print(f"{lab}: {len(WIDTHS)} widths, {navigation}, original controls passed", flush=True)
        browser.close()
    return records


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--labs', nargs='+', choices=LABS, default=LABS)
    parser.add_argument('--screenshots', type=Path)
    parser.add_argument('--chromium')
    args = parser.parse_args()
    if args.screenshots:
        args.screenshots.mkdir(parents=True, exist_ok=True)
    records = run(args.labs, args.screenshots, args.chromium)
    if args.screenshots:
        (args.screenshots / 'layout-report.json').write_text(json.dumps(records, indent=2) + '\n')
    print(f"Passed {len(records)} view/viewport checks; no ROS simulation was run.")


if __name__ == '__main__':
    main()
