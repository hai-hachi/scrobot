"""Interactive offline Chromium check; no ROS/Gazebo/network required."""
from __future__ import annotations
from pathlib import Path
from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[4]

FIXTURE = '''<!doctype html><html><body class="planner-lab">\n<header class="sc-masthead"><div class="sc-head-status"></div></header>\n<div class="sc-shell">
<aside class="sidebar"><header><span class="monogram">S·</span><b>SCROBOT</b></header><p class="label-upper">TEST LAB</p></aside>
<main class="sc-content">
<div class="hero"><h1>Test Lab</h1><p class="fineprint sc-description">Optional explanation about testing a robot controller and tracing the result.</p><p class="warning">Warning: sensor calibration is missing.</p></div>
<div class="metrics"><div class="metric"><small>RTF</small><strong>1.00</strong></div><div class="metric"><small>CPU</small><strong>12%</strong></div></div>
<div class="section-tabs" role="tablist" aria-label="Test sections"><button class="tab active" role="tab" aria-selected="true">Setup</button><button class="tab" role="tab" aria-selected="false">Results</button></div>
<div class="panel"><div class="between"><h2>Shared card</h2><span>Level A</span></div><div class="field"><label for="fixture-number">Maximum speed</label><input id="fixture-number" type="number" value="0.5"></div><button class="btn primary" type="button">Run</button></div>
<div class="notice">Information: fixture ready.</div>
<div class="panel"><table id="topics"><thead><tr><th>ROS topic</th><th>Target sim Hz</th><th>Wall Hz</th><th>Sim Hz</th><th>Header p95 jitter (ms)</th><th>Assessment</th></tr></thead><tbody><tr><td>/odom</td><td>100</td><td>25</td><td>100</td><td>5.1</td><td>Pass</td></tr></tbody></table></div>
<details class="sc-diagnostics" open><summary>Runtime logs</summary><details open><summary>Stack</summary><pre id="stack">INFO first\nERROR second</pre></details><details><summary>Viewer</summary><pre id="viewer">VIEWER started</pre></details></details>
</main></div><footer class="sc-actionbar"><div class="action-status"><div id="action-state">Simulation stopped</div><small id="publish-state">Configuration saved · ready</small></div><div class="actions"><button id="save">Save YAML</button><button id="run">Run</button><button id="start">Start</button><button id="cancel">Cancel</button><button id="stop">Stop</button><button id="gazebo-toggle" aria-pressed="false">Gazebo</button></div></footer></body></html>'''


def test_components():
    with sync_playwright() as p:
        browser = p.chromium.launch(headless=True, executable_path='/usr/bin/chromium', args=['--no-sandbox'])
        try:
            page = browser.new_page(viewport={'width': 1040, 'height': 768})
            errors=[]
            page.on('pageerror', lambda e: errors.append(str(e)))
            page.set_content(FIXTURE)
            page.add_style_tag(path=str(ROOT / 'tools/labs/shared/lab_theme.css'))
            page.add_style_tag(path=str(ROOT / 'tools/labs/shared/lab_components.css'))
            page.add_script_tag(path=str(ROOT / 'tools/labs/shared/lab_components.js'))
            assert page.locator('#sc-description-visible').count()==1
            card = page.locator('main .panel').first
            card_style = card.evaluate('(el) => {const s=getComputedStyle(el);return {padding:s.padding,borderRadius:s.borderRadius,borderWidth:s.borderTopWidth}}')
            assert card_style == {'padding':'12px','borderRadius':'6px','borderWidth':'1px'}, card_style
            heading = card.locator('[data-sc-card-header]')
            assert heading.count()==1
            assert heading.evaluate('(el)=>getComputedStyle(el).fontSize')=='14px'
            measurement = page.locator('[data-sc-component="measurement"]').first
            assert measurement.evaluate('(el)=>getComputedStyle(el).padding')=='9px 12px'
            field = page.locator('#fixture-number')
            assert field.evaluate('(el)=>getComputedStyle(el).height')=='34px'
            primary = card.locator('button.primary')
            assert primary.evaluate('(el)=>getComputedStyle(el).minHeight')=='30px'
            tab = page.locator('[data-sc-component="section-tab"]').first
            assert tab.evaluate('(el)=>getComputedStyle(el).minHeight')=='34px'
            assert page.locator('[data-sc-component="notice"]:not(#notice)').is_visible()
            # The canonical notice is a full-width, auto-growing region. Long
            # controller startup instructions must wrap and remain readable.
            page.wait_for_function("() => Boolean(window.SCROBOT?.notify && document.querySelector('#sc-notice-host #notice'))")
            long_error = (
                "Nav2 ROS-clock controller overlay is not active. Run: "
                "python3 tools/labs/performance_lab/prepare_nav2_sim_clock.py --build; "
                "source install/setup.bash. Unpatched Jazzy WallRate would invalidate 0.25 RTF tracking."
            )
            page.evaluate("(message) => window.SCROBOT.notify(message, 'error')", long_error)
            notice = page.locator('#sc-notice-host #notice')
            assert notice.is_visible()
            assert notice.inner_text() == long_error
            assert notice.get_attribute('role') == 'alert'
            assert notice.get_attribute('aria-live') == 'assertive'
            for width in (1920, 768, 390):
                page.set_viewport_size({'width':width,'height':900})
                geometry = notice.evaluate("""el => {
                    const s=getComputedStyle(el), r=el.getBoundingClientRect();
                    return {width:r.width, parent:el.parentElement.clientWidth,
                            scrollWidth:el.scrollWidth, clientWidth:el.clientWidth,
                            scrollHeight:el.scrollHeight, clientHeight:el.clientHeight,
                            maxHeight:s.maxHeight, whiteSpace:s.whiteSpace,
                            overflowWrap:s.overflowWrap};
                }""")
                assert geometry['width'] <= geometry['parent'] + 1, (width,geometry)
                assert geometry['scrollWidth'] <= geometry['clientWidth'] + 1, (width,geometry)
                assert geometry['scrollHeight'] <= geometry['clientHeight'] + 1, (width,geometry)
                assert geometry['maxHeight'] == 'none', geometry
                assert geometry['whiteSpace'] == 'pre-wrap', geometry
                assert geometry['overflowWrap'] == 'anywhere', geometry
            page.evaluate("() => window.SCROBOT.notify('Temporary notice', 'success', {durationMs:50})")
            page.wait_for_timeout(120)
            assert notice.is_hidden()
            page.set_viewport_size({'width':1040,'height':768})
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
            order=page.locator('.sc-actionbar button').all_text_contents()
            assert order==['Start','Stop','Run','Cancel','Save YAML','Gazebo'],order
            desktop_bar=page.evaluate("""() => {
              const status=document.querySelector('.action-status').getBoundingClientRect();
              const firstButton=document.querySelector('.sc-actionbar .sc-action-cluster button').getBoundingClientRect();
              return {
                height:document.querySelector('.sc-actionbar').getBoundingClientRect().height,
                statusHeight:status.height,
                statusWidth:status.width,
                statusRight:status.right,
                firstButtonLeft:firstButton.left,
                footerToken:getComputedStyle(document.documentElement).getPropertyValue('--sc-footer-height').trim()
              };
            }""")
            assert desktop_bar['height']==64,desktop_bar
            assert desktop_bar['statusHeight']==36,desktop_bar
            assert desktop_bar['statusWidth']<=360,desktop_bar
            assert desktop_bar['statusRight']<desktop_bar['firstButtonLeft'],desktop_bar
            assert desktop_bar['footerToken']=='64px',desktop_bar
            page.set_viewport_size({'width':768,'height':768})
            page.wait_for_timeout(120)
            mobile_bar=page.evaluate("""() => ({
              height:document.querySelector('.sc-actionbar').getBoundingClientRect().height,
              bottomPadding:parseFloat(getComputedStyle(document.querySelector('main')).paddingBottom),
              footerToken:getComputedStyle(document.documentElement).getPropertyValue('--sc-footer-height').trim()
            })""")
            assert mobile_bar['height']>=90,mobile_bar
            assert mobile_bar['footerToken']==f"{round(mobile_bar['height'])}px",mobile_bar
            assert mobile_bar['bottomPadding']>=mobile_bar['height']+15,mobile_bar
            # FHD and QHD use identical component dimensions.
            dimensions = []
            for width in (1920,2560):
                page.set_viewport_size({'width':width,'height':1080 if width==1920 else 1440})
                dimensions.append(page.locator('main .panel').first.evaluate(
                    '(el)=>({padding:getComputedStyle(el).padding,radius:getComputedStyle(el).borderRadius})'
                ))
            assert dimensions[0] == dimensions[1], dimensions
            assert not errors,errors
            print('Shared component controls passed browser checks')
        finally:
            browser.close()



def test_mesh_style_message_channels():
    """Keyed Infrastructure and Notifications behave like the MESH adapter contract."""
    with sync_playwright() as p:
        browser = p.chromium.launch(headless=True, executable_path='/usr/bin/chromium',
                                    args=['--no-sandbox'])
        try:
            page = browser.new_page(viewport={'width':1920,'height':1080})
            errors=[]
            page.on('pageerror', lambda error: errors.append(str(error)))
            page.set_content("""<!doctype html><html><body class="sc-lab sc-camera"
              data-sc-message-prototype="shared">
              <header class="sc-masthead"><div class="sc-head-status"></div></header>
              <div class="sc-shell"><main class="sc-content">
                <header class="sc-hero"><h1>Camera Lab</h1><p id="health">Camera simulation · Running</p></header>
              </main></div>
              <footer class="sc-actionbar"><div class="sc-experiment-status" role="status" aria-live="polite"></div></footer>
              </body></html>""")
            page.add_style_tag(path=str(ROOT / 'tools/labs/shared/lab_theme.css'))
            page.add_style_tag(path=str(ROOT / 'tools/labs/shared/lab_components.css'))
            page.add_style_tag(content="""
              body.sc-camera .sc-infrastructure-panel{width:100%;min-width:0;box-sizing:border-box}
              body.sc-camera .sc-contextual-message{max-width:100%;overflow-wrap:anywhere}
            """)
            page.add_script_tag(path=str(ROOT / 'tools/labs/shared/lab_components.js'))

            panel=page.locator('main .sc-infrastructure-panel')
            assert panel.count()==1
            page.wait_for_function("() => Boolean(window.SCROBOT?.setInfrastructureMessage && document.querySelector('#sc-notice-host #notice'))")

            page.evaluate("""() => {
              window.SCROBOT.reportConnection('connected');
              window.SCROBOT.setInfrastructureMessage('camera-runtime',
                'Gazebo process exited. Open Diagnostics for process output.','error');
              window.SCROBOT.setInfrastructureMessage('camera-rgb-stream',
                'Waiting for fresh RGB camera frames.','warning');
            }""")
            keyed=panel.locator('[data-sc-infrastructure-key]')
            assert keyed.count()==2
            assert panel.locator('[data-sc-infrastructure-key="camera-runtime"]').get_attribute('data-sc-state')=='failure'
            assert panel.locator('[data-sc-infrastructure-key="camera-runtime"] .sc-infrastructure-detail').inner_text()==(
                'Gazebo process exited. Open Diagnostics for process output.')

            # Re-polling updates the stable key instead of appending another row.
            page.evaluate("""() => window.SCROBOT.setInfrastructureMessage(
              'camera-runtime','Gazebo process recovered; runtime is ready.','warning')""")
            assert keyed.count()==2
            assert panel.locator('[data-sc-infrastructure-key="camera-runtime"] .sc-infrastructure-detail').inner_text()==(
                'Gazebo process recovered; runtime is ready.')
            page.evaluate("() => window.SCROBOT.clearInfrastructureMessage('camera-rgb-stream')")
            assert keyed.count()==1

            badge=page.locator('.sc-connection-badge')
            assert badge.inner_text()=='Backend: Connected'
            page.evaluate("""() => {
              window.SCROBOT.notify('AprilTag sweep started across 10 robot poses.','success');
              const slot=document.querySelector('.sc-experiment-status');
              const heading=document.createElement('strong');
              heading.className='sc-experiment-heading';
              heading.textContent='Camera · Distance sweep running';
              const detail=document.createElement('span');
              detail.className='sc-experiment-detail';
              detail.textContent='3/10 pose commands · 3 measurements recorded';
              slot.dataset.state='running';
              slot.replaceChildren(heading,detail);
            }""")
            notice=page.locator('#sc-notice-host #notice')
            assert notice.is_visible()
            assert notice.inner_text()=='AprilTag sweep started across 10 robot poses.'
            slot=page.locator('.sc-experiment-status')
            assert slot.get_attribute('data-state')=='running'
            assert slot.locator('.sc-experiment-heading').inner_text()=='Camera · Distance sweep running'
            assert slot.locator('.sc-experiment-detail').inner_text().startswith('3/10')

            page.evaluate("""() => window.SCROBOT.notify(
              'ROS/Gazebo operation failed. Inspect Diagnostics for the detailed log.','error')""")
            assert notice.is_visible()
            assert notice.get_attribute('role')=='alert'
            assert notice.get_attribute('aria-live')=='assertive'

            for width in (1920,2560):
                page.set_viewport_size({'width':width,'height':1080 if width==1920 else 1440})
                geometry=panel.evaluate("""el => ({
                  width:el.getBoundingClientRect().width,
                  parent:el.parentElement.clientWidth,
                  scroll:el.scrollWidth,client:el.clientWidth
                })""")
                assert geometry['width']<=geometry['parent']+1,(width,geometry)
                assert geometry['scroll']<=geometry['client']+1,(width,geometry)
            assert not errors,errors
            print('MESH-style message channels passed FHD/QHD browser checks')
        finally:
            browser.close()


def test_yolo_style_message_channels():
    """YOLO uses the same MESH Infrastructure, Notification and Experiment surfaces."""
    with sync_playwright() as p:
        browser = p.chromium.launch(headless=True, executable_path='/usr/bin/chromium',
                                    args=['--no-sandbox'])
        try:
            page = browser.new_page(viewport={'width':1920,'height':1080})
            errors=[]
            page.on('pageerror', lambda error: errors.append(str(error)))
            page.set_content("""<!doctype html><html><body class="sc-lab sc-yolo"
              data-sc-message-prototype="shared">
              <header class="sc-masthead"><div class="sc-head-status">
                <span class="sc-status-badge sc-infrastructure-badge" id="yolo-simulation-badge">Simulation: Running</span>
              </div></header>
              <div class="sc-shell"><main class="sc-content">
                <header class="sc-hero"><h1>YOLO Lab</h1><p id="sceneStatus">Inspection scene · Ready · 18 production shuttles generated.</p></header>
              </main></div>
              <footer class="sc-actionbar"><div class="sc-experiment-status" role="status" aria-live="polite"></div></footer>
              </body></html>""")
            page.add_style_tag(path=str(ROOT / 'tools/labs/shared/lab_theme.css'))
            page.add_style_tag(path=str(ROOT / 'tools/labs/shared/lab_components.css'))
            page.add_style_tag(content="""
              body.sc-yolo .sc-infrastructure-panel{width:100%;min-width:0;box-sizing:border-box}
              body.sc-yolo .sc-contextual-message{max-width:100%;overflow-wrap:anywhere}
            """)
            page.add_script_tag(path=str(ROOT / 'tools/labs/shared/lab_components.js'))

            panel=page.locator('main .sc-infrastructure-panel')
            assert panel.count()==1
            page.wait_for_function("() => Boolean(window.SCROBOT?.setInfrastructureMessage && document.querySelector('#sc-notice-host #notice'))")
            assert panel.get_by_text('Inspection scene · Ready · 18 production shuttles generated.').count()==1

            page.evaluate("""() => {
              window.SCROBOT.reportConnection('connected');
              window.SCROBOT.setInfrastructureMessage('yolo-runtime',
                'YOLO Lab Gazebo runtime failed. Open Diagnostics for process output.','error');
              window.SCROBOT.setInfrastructureMessage('yolo-camera-stream',
                'Waiting for fresh RGB frames on the YOLO Lab camera stream.','warning');
            }""")
            keyed=panel.locator('[data-sc-infrastructure-key]')
            assert keyed.count()==2
            assert panel.locator('[data-sc-infrastructure-key="yolo-runtime"]').get_attribute('data-sc-state')=='failure'
            assert panel.locator('[data-sc-infrastructure-key="yolo-runtime"] .sc-infrastructure-detail').inner_text()==(
                'YOLO Lab Gazebo runtime failed. Open Diagnostics for process output.')

            page.evaluate("""() => window.SCROBOT.setInfrastructureMessage(
              'yolo-runtime','YOLO Lab runtime recovered.','warning')""")
            assert keyed.count()==2
            assert panel.locator('[data-sc-infrastructure-key="yolo-runtime"] .sc-infrastructure-detail').inner_text()==(
                'YOLO Lab runtime recovered.')
            page.evaluate("() => window.SCROBOT.clearInfrastructureMessage('yolo-camera-stream')")
            assert keyed.count()==1

            assert page.locator('#yolo-simulation-badge').inner_text()=='Simulation: Running'
            assert page.locator('.sc-connection-badge').inner_text()=='Backend: Connected'
            page.evaluate("""() => {
              window.SCROBOT.notify('Dataset capture started.','success');
              const slot=document.querySelector('.sc-experiment-status');
              const heading=document.createElement('strong');
              heading.className='sc-experiment-heading';
              heading.textContent='YOLO · Dataset capture running';
              const detail=document.createElement('span');
              detail.className='sc-experiment-detail';
              detail.textContent='120/300 images · 40.0%';
              slot.dataset.state='running';
              slot.replaceChildren(heading,detail);
            }""")
            notice=page.locator('#sc-notice-host #notice')
            assert notice.is_visible()
            assert notice.inner_text()=='Dataset capture started.'
            slot=page.locator('.sc-experiment-status')
            assert slot.get_attribute('data-state')=='running'
            assert slot.locator('.sc-experiment-heading').inner_text()=='YOLO · Dataset capture running'
            assert slot.locator('.sc-experiment-detail').inner_text()=='120/300 images · 40.0%'

            page.evaluate("""() => window.SCROBOT.notify(
              'Training process failed. Inspect Diagnostics for task output.','error')""")
            assert notice.is_visible()
            assert notice.get_attribute('role')=='alert'
            assert notice.get_attribute('aria-live')=='assertive'

            for width in (1920,2560):
                page.set_viewport_size({'width':width,'height':1080 if width==1920 else 1440})
                geometry=panel.evaluate("""el => ({
                  width:el.getBoundingClientRect().width,
                  parent:el.parentElement.clientWidth,
                  scroll:el.scrollWidth,client:el.clientWidth
                })""")
                assert geometry['width']<=geometry['parent']+1,(width,geometry)
                assert geometry['scroll']<=geometry['client']+1,(width,geometry)
            assert not errors,errors
            print('MESH-style YOLO message channels passed FHD/QHD browser checks')
        finally:
            browser.close()


def test_publish_and_save_actions_do_not_overlap():
    """Planner and Tracker compound publish controls keep clear space before Save YAML."""
    with sync_playwright() as p:
        browser = p.chromium.launch(headless=True, executable_path='/usr/bin/chromium',
                                    args=['--no-sandbox'])
        try:
            for wrapper_class, local_css in (
                ("publish-control", """
                    .publish-control{display:flex;align-items:stretch;gap:5px;max-width:100%}
                    .publish-control select{max-width:160px}
                """),
                ("publish-tracker-control", """
                    .publish-tracker-control{display:flex;align-items:center;gap:5px;flex-shrink:0}
                    .publish-tracker-control select{max-width:180px}
                """),
            ):
                for width in (1920, 1440, 1024, 900, 768):
                    page = browser.new_page(viewport={'width': width, 'height': 900})
                    page.set_content(f"""
                    <!doctype html><html><body class="planner-lab">
                    <main class="sc-content"><p>Test workspace</p></main>
                    <footer class="sc-actionbar">
                      <div class="action-status"><div>Ready</div><small>Configuration loaded</small></div>
                      <div class="actions">
                        <div class="{wrapper_class}">
                          <select aria-label="Target to publish"><option>Long controller or planner name</option></select>
                          <button id="publish-main" type="button">Publish</button>
                        </div>
                        <button id="save-settings" type="button">Save YAML</button>
                        <button id="load-settings" type="button">Load YAML</button>
                        <button id="start" type="button">Start</button>
                        <button id="run" type="button">Run</button>
                        <button id="stop" type="button">Stop</button>
                        <button id="gazebo" type="button">Gazebo</button>
                        <button id="rviz" type="button">RViz</button>
                      </div>
                    </footer></body></html>
                    """)
                    page.add_style_tag(path=str(ROOT / 'tools/labs/shared/lab_theme.css'))
                    page.add_style_tag(content=local_css)
                    page.add_style_tag(path=str(ROOT / 'tools/labs/shared/lab_components.css'))
                    page.add_script_tag(path=str(ROOT / 'tools/labs/shared/lab_components.js'))
                    page.wait_for_timeout(30)
                    geometry = page.evaluate("""(wrapperClass) => {
                      const wrapper=document.querySelector('.'+CSS.escape(wrapperClass));
                      const publish=document.querySelector('#publish-main').getBoundingClientRect();
                      const group=wrapper.getBoundingClientRect();
                      const save=document.querySelector('#save-settings').getBoundingClientRect();
                      return {wrapperRight:group.right,publishRight:publish.right,
                              saveLeft:save.left,wrapperWidth:group.width,
                              saveWidth:save.width,viewport:innerWidth};
                    }""", wrapper_class)
                    assert geometry['wrapperWidth'] > 0, (wrapper_class, width, geometry)
                    assert geometry['wrapperRight'] <= geometry['saveLeft'] + 1, (
                        wrapper_class, width, geometry)
                    assert geometry['publishRight'] <= geometry['saveLeft'] + 1, (
                        wrapper_class, width, geometry)
                    page.close()
        finally:
            browser.close()


if __name__ == '__main__':
    test_components()
    test_mesh_style_message_channels()
    test_yolo_style_message_channels()
    test_publish_and_save_actions_do_not_overlap()
