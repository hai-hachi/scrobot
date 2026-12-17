"""Interactive offline Chromium check; no ROS/Gazebo/network required."""
from __future__ import annotations
from pathlib import Path
from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[4]

FIXTURE = '''<!doctype html><html><body><main>
<div class="hero"><h1>Test Lab</h1><p class="fineprint">Optional explanation about testing a robot controller and tracing the result.</p><p class="warning">Warning: sensor calibration is missing.</p></div>
<div class="panel"><table id="topics"><thead><tr><th>ROS topic</th><th>Target sim Hz</th><th>Wall Hz</th><th>Sim Hz</th><th>Header p95 jitter (ms)</th><th>Assessment</th></tr></thead><tbody><tr><td>/odom</td><td>100</td><td>25</td><td>100</td><td>5.1</td><td>Pass</td></tr></tbody></table></div>
<details class="sc-diagnostics" open><summary>Runtime logs</summary><details open><summary>Stack</summary><pre id="stack">INFO first\nERROR second</pre></details><details><summary>Viewer</summary><pre id="viewer">VIEWER started</pre></details></details>
<footer class="actionbar"><div class="actions"><button id="save">Save YAML</button><button id="run">Run</button><button id="start">Start</button><button id="cancel">Cancel</button><button id="stop">Stop</button><button id="gazebo-toggle" aria-pressed="false">Gazebo</button></div></footer>
</main></body></html>'''


def test_components():
    with sync_playwright() as p:
        browser = p.chromium.launch(headless=True, executable_path='/usr/bin/chromium', args=['--no-sandbox'])
        try:
            page = browser.new_page(viewport={'width': 1040, 'height': 768})
            errors=[]
            page.on('pageerror', lambda e: errors.append(str(e)))
            page.set_content(FIXTURE)
            page.add_style_tag(path=str(ROOT / 'tools/labs/shared/lab_components.css'))
            page.add_script_tag(path=str(ROOT / 'tools/labs/shared/lab_components.js'))
            assert page.locator('#sc-description-visible').count()==1
            assert page.locator('[data-sc-description="1"]').first.is_hidden()
            assert page.get_by_text('Warning: sensor calibration is missing.').is_visible()
            page.locator('#sc-description-visible').check()
            assert page.locator('[data-sc-description="1"]').first.is_visible()
            # Opaque-origin fixture denies localStorage; toggling must still work.
            assert page.locator('.sc-log-controls select option').count()==2
            assert 'INFO first' in page.locator('.sc-log-preview').inner_text()
            page.locator('.sc-log-controls input').fill('ERROR')
            assert page.locator('.sc-log-preview').inner_text()=='ERROR second'
            page.locator('.sc-log-controls button.sc-log-pause').click()
            page.locator('#stack').evaluate('(el) => {el.textContent="ERROR newer"}')
            page.wait_for_timeout(1000)
            assert page.locator('.sc-log-preview').inner_text()=='ERROR second'
            page.locator('.sc-log-controls button.sc-log-pause').click()
            page.wait_for_timeout(900)
            assert page.locator('.sc-log-preview').inner_text()=='ERROR newer'
            assert page.locator('#topics th').nth(4).is_hidden()
            page.locator('.sc-topic-advanced-toggle input').check()
            assert page.locator('#topics th').nth(4).is_visible()
            page.locator('#topics tbody').evaluate('(el)=>{el.innerHTML="<tr><td>/clock</td><td>100</td><td>25</td><td>100</td><td>3</td><td>Pass</td></tr>"}')
            assert page.locator('#topics tbody td').nth(4).is_visible()
            order=page.locator('.actionbar button').all_text_contents()
            assert order==['Start','Stop','Run','Cancel','Save YAML','Gazebo'],order
            assert not errors,errors
            print('Shared component controls passed browser checks')
        finally:
            browser.close()


if __name__ == '__main__':
    test_components()
