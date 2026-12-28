"""Offline contract tests for the lab-wide component layer."""
from __future__ import annotations

import unittest
from pathlib import Path

from tools.labs.shared.browser_assets import browser_asset
from tools.labs.shared.sync_lab_theme import INLINE, PERFORMANCE_HTML, ROOT, expected_for


class SharedComponentContracts(unittest.TestCase):
    def test_standalone_bundle_is_synchronized(self):
        for path in (*INLINE, PERFORMANCE_HTML):
            with self.subTest(path=path):
                source = path.read_text()
                self.assertIn('id="scrobot-components"', source)
                self.assertEqual(source.count('SCROBOT_LAB_COMPONENTS_BEGIN'), 1)
                self.assertEqual(expected_for(path, source), source)

    def test_nav2_sections_use_same_assets(self):
        root = ROOT / 'tools/labs/nav2_lab'
        for path in [root / 'planning/web/index.html', root / 'tracking/web/index.html', root / 'integration/web/index.html']:
            with self.subTest(path=path):
                html = path.read_text()
                self.assertIn('/lab-components.js', html)
                self.assertIn('/lab-components.css', html)
        entrypoint = (root / 'planning/web_server.py').read_text()
        self.assertIn('from planning.http_api import Handler', entrypoint)
        backend = (root / 'planning/http_api.py').read_text()
        self.assertIn('browser_asset(path,nav2=True)', backend)
        for route, filename, mime in (
            ('/lab-components.js', 'lab_components.js', 'application/javascript'),
            ('/lab-components.css', 'lab_components.css', 'text/css'),
        ):
            with self.subTest(route=route):
                source, content_type = browser_asset(route, nav2=True)
                self.assertEqual(source, ROOT / 'tools/labs/shared' / filename)
                self.assertTrue(source.is_file())
                self.assertEqual(content_type, mime + '; charset=utf-8')

    def test_level_a_shared_assets_and_contract(self):
        theme = (ROOT / 'tools/labs/shared/lab_theme.css').read_text()
        css = (ROOT / 'tools/labs/shared/lab_components.css').read_text()
        js = (ROOT / 'tools/labs/shared/lab_components.js').read_text()
        for token in (
            '--sc-font-body:13px', '--sc-space-md:12px',
            '--sc-control-height:34px', '--sc-button-height:30px',
            '--sc-toolbar-button-height:28px',
        ):
            with self.subTest(token=token):
                self.assertIn(token, theme)
        for role in (
            'data-sc-component="card"', 'data-sc-card-header',
            'data-sc-component="measurement"', 'data-sc-component="telemetry"',
            'data-sc-component="section-tabs"', 'data-sc-component="section-tab"',
            'data-sc-component="notice"', 'data-sc-component="table"',
        ):
            with self.subTest(role=role):
                self.assertIn(role, css)
        for hook in ('function tabContract()', 'function fieldContract()',
                     'function tableContract()', 'function notificationContract()'):
            with self.subTest(hook=hook):
                self.assertIn(hook, js)

    def test_shared_notice_is_full_width_and_wraps_long_errors(self):
        css = (ROOT / 'tools/labs/shared/lab_components.css').read_text()
        js = (ROOT / 'tools/labs/shared/lab_components.js').read_text()
        layout = (ROOT / 'tools/labs/shared/lab_layout.js').read_text()
        for token in (
            '.sc-notice-host', '.sc-notice', 'width:100%',
            'max-height:none', 'white-space:pre-wrap',
            'overflow-wrap:anywhere',
        ):
            with self.subTest(token=token):
                self.assertIn(token, css)
        self.assertIn('window.SCROBOT.notify', js)
        self.assertIn("anchor.after(host)", js)
        self.assertIn("'aria-live'", js)
        self.assertNotIn("putStatus('toast')", layout)
        self.assertNotIn("putStatus('notice')", layout)

        notification_adapters = (
            'nav2_lab/planning/web/app.js',
            'nav2_lab/tracking/web/app.js',
            'nav2_lab/integration/web/app.js',
            'lighting_lab/web/index.html',
            'camera_lab/web/index.html',
            'mobility_lab/web/index.html',
            'odometry_lab/web/app.js',
            'yolo_lab/web/index.html',
            'mesh_lab/web/index.html',
            'performance_lab/web/app.js',
            'mission_lab/web/app.js',
            'lab_hub/web/app.js',
        )
        for relative in notification_adapters:
            source = (ROOT / 'tools/labs' / relative).read_text(encoding='utf-8')
            with self.subTest(adapter=relative):
                self.assertIn('SCROBOT', source)

    def test_theme_asset_is_available_to_all_native_shells(self):
        for route, filename in (
            ('/lab-theme.css', 'lab_theme.css'),
            ('/lab-components.css', 'lab_components.css'),
        ):
            with self.subTest(route=route):
                source, content_type = browser_asset(route, nav2=True)
                self.assertEqual(source, ROOT / 'tools/labs/shared' / filename)
                self.assertEqual(content_type, 'text/css; charset=utf-8')
        source, content_type = browser_asset('/lab-theme.css')
        self.assertEqual(source, ROOT / 'tools/labs/shared/lab_theme.css')
        self.assertEqual(content_type, 'text/css; charset=utf-8')
        pages = (
            ROOT / 'tools/labs/nav2_lab/planning/web/index.html',
            ROOT / 'tools/labs/nav2_lab/tracking/web/index.html',
            ROOT / 'tools/labs/nav2_lab/integration/web/index.html',
            ROOT / 'tools/labs/mission_lab/web/index.html',
            ROOT / 'tools/labs/lab_hub/web/index.html',
        )
        for path in pages:
            with self.subTest(path=path):
                html = path.read_text(encoding='utf-8')
                self.assertIn('/lab-theme.css', html)
                self.assertIn('/lab-components.css', html)


    def test_native_lab_pages_use_one_semantic_main(self):
        root = ROOT / 'tools/labs'
        pages = (
            root / 'nav2_lab/planning/web/index.html',
            root / 'nav2_lab/tracking/web/index.html',
            root / 'nav2_lab/integration/web/index.html',
            root / 'mission_lab/web/index.html',
        )
        for path in pages:
            with self.subTest(path=path):
                html = path.read_text(encoding='utf-8')
                self.assertIn('<div class="sc-shell">', html)
                self.assertIn('<main class="sc-content">', html)
                self.assertNotIn('<div class="content">', html)
                self.assertIn('</main></div>\n<footer class="actionbar sc-actionbar">', html)
                self.assertIn('<footer class="actionbar sc-actionbar">', html)
        for path in (
            root / 'nav2_lab/planning/web/style.css',
            root / 'nav2_lab/tracking/web/style.css',
            root / 'nav2_lab/integration/web/style.css',
            root / 'shared/lab_components.css',
        ):
            with self.subTest(path=path):
                css = path.read_text(encoding='utf-8')
                self.assertNotIn('.shell main .content', css)
                self.assertNotIn('.sc-shell main .content', css)
        layout = (root / 'shared/lab_layout.js').read_text(encoding='utf-8')
        self.assertIn('function normalizeShell(main)', layout)
        self.assertIn("main.classList.remove('content')", layout)
        self.assertIn("main.classList.add('sc-content')", layout)
        standalone = (
            root / 'lighting_lab/web/index.html',
            root / 'camera_lab/web/index.html',
            root / 'mobility_lab/web/index.html',
            root / 'odometry_lab/web/dashboard.html',
            root / 'yolo_lab/web/index.html',
            root / 'mesh_lab/web/index.html',
            root / 'performance_lab/web/index.html',
        )
        for path in standalone:
            with self.subTest(path=path):
                html = path.read_text(encoding='utf-8')
                self.assertNotRegex(html, r'<main\b[^>]*class="[^"]*\b(?:shell|wrap)\b')
        hub = (root / 'lab_hub/web/index.html').read_text(encoding='utf-8')
        self.assertIn('<div class="sc-shell">', hub)

    def test_single_native_viewer_buttons(self):
        html = (ROOT / 'tools/labs/mesh_lab/index.html').read_text()
        self.assertIn('id="rviz-toggle"', html)
        self.assertNotIn('>Open RViz</button><button', html)
        performance = (ROOT / 'tools/labs/performance_lab/web/index.html').read_text()
        for item in ('gazebo-toggle', 'rviz-toggle'):
            self.assertIn(f'id="{item}"', performance)
        for old in ('gazebo-open', 'gazebo-close', 'rviz-open', 'rviz-close'):
            self.assertNotIn(f'id="{old}"', performance)
        js = (ROOT / 'tools/labs/performance_lab/web/app.js').read_text()
        self.assertIn('Boolean(status?.gazebo_gui?.running)', js)
        self.assertIn('Boolean(status?.rviz_running)', js)


    def test_message_surfaces_have_one_semantic_destination(self):
        js = (ROOT / 'tools/labs/shared/lab_components.js').read_text()
        css = (ROOT / 'tools/labs/shared/lab_components.css').read_text()
        layout = (ROOT / 'tools/labs/shared/lab_layout.js').read_text()
        app = (ROOT / 'tools/labs/performance_lab/web/app.js').read_text()
        html = (ROOT / 'tools/labs/performance_lab/web/index.html').read_text()

        for token in (
            'sc-infrastructure-panel', 'sc-infrastructure-empty',
            'sc-connection-message', 'sc-notice-host',
            '__scPendingNotifications', '__scPendingInfrastructure',
        ):
            with self.subTest(token=token):
                self.assertIn(token, js)
        for token in (
            '.sc-infrastructure-panel', '.sc-notice-host',
            '.sc-experiment-status', '.sc-contextual-message',
            'overflow-wrap:anywhere',
        ):
            with self.subTest(token=token):
                self.assertIn(token, css)
        self.assertIn("status.id='sc-experiment-status'", layout)
        self.assertNotIn("putStatus('top-status')", layout)
        self.assertIn('function renderExperimentStatus(data)', app)
        self.assertIn("renderExperimentStatus(result)", app)
        self.assertIn("class=\"fineprint sc-contextual-message\" id=\"run-info\"", html)
        self.assertIn("status.id='sc-experiment-status'", html)
        self.assertIn('data-sc-message-prototype="performance"', html)
        self.assertEqual(expected_for(PERFORMANCE_HTML, html), html)

        mesh_html = (ROOT / 'tools/labs/mesh_lab/web/index.html').read_text()
        self.assertIn('data-sc-message-prototype="shared"', mesh_html)
        self.assertIn("setInfrastructureMessage?.('gazebo-scene'", mesh_html)
        self.assertIn('renderMeshExperimentStatus(', mesh_html)
        self.assertIn("meshNotify(body.message||'Completed','success')", mesh_html)
        self.assertIn('class="muted sc-contextual-message" id="auditError"', mesh_html)
        self.assertNotIn('function experimentNotice(', mesh_html)

        lighting_html = (ROOT / 'tools/labs/lighting_lab/web/index.html').read_text()
        self.assertIn('<body class="sc-lighting" data-sc-message-prototype="shared">', lighting_html)
        for relative in (
            'lighting_lab/web/index.html', 'camera_lab/web/index.html',
            'mobility_lab/web/index.html', 'odometry_lab/web/dashboard.html',
            'yolo_lab/web/index.html', 'mesh_lab/web/index.html',
        ):
            other = (ROOT / 'tools/labs' / relative).read_text(encoding='utf-8')
            with self.subTest(prototype_is_opt_in=relative):
                self.assertNotIn('data-sc-message-prototype="performance"', other)


    def test_camera_and_yolo_follow_mesh_message_ownership(self):
        js = (ROOT / 'tools/labs/shared/lab_components.js').read_text(encoding='utf-8')
        mesh = (ROOT / 'tools/labs/mesh_lab/web/index.html').read_text(encoding='utf-8')
        camera = (ROOT / 'tools/labs/camera_lab/web/index.html').read_text(encoding='utf-8')
        yolo = (ROOT / 'tools/labs/yolo_lab/web/index.html').read_text(encoding='utf-8')

        for page in (camera, yolo):
            with self.subTest(page='Camera' if page is camera else 'YOLO'):
                self.assertIn('data-sc-message-prototype="shared"', page)
                self.assertNotIn('data-sc-infrastructure-card="grid"', page)
                self.assertNotIn('setInfrastructureServices', page)
                self.assertIn('SCROBOT.notify', page)
                self.assertIn('sc-contextual-message', page)
                self.assertIn('sc-experiment-heading', page)
                self.assertIn('sc-experiment-detail', page)

        for token in (
            'setInfrastructureMessage', 'clearInfrastructureMessage',
            'reportConnection', 'SCROBOT.notify',
        ):
            with self.subTest(shared_api=token):
                self.assertIn(token, js)

        # MESH is the concrete adapter reference: stable keyed conditions,
        # one two-line experiment slot, shared one-shot notifications and logs.
        self.assertIn("setInfrastructureMessage?.('gazebo-scene'", mesh)
        self.assertIn('renderMeshExperimentStatus(', mesh)
        self.assertIn("window.SCROBOT.notify(text,severity)", mesh)

        # Camera and YOLO must use MESH's exact Infrastructure surface, not a
        # second notification banner or a lab-specific Experiment card style.
        mesh_css_start = mesh.index('body.sc-mesh .sc-infrastructure-panel{')
        mesh_css_end = mesh.index('body.sc-mesh .sc-mesh-columns{', mesh_css_start)
        mesh_message_css = mesh[mesh_css_start:mesh_css_end].rstrip()
        self.assertIn(mesh_message_css.replace('sc-mesh', 'sc-camera'), camera)
        self.assertIn(mesh_message_css.replace('sc-mesh', 'sc-yolo'), yolo)
        for lab, page in (('camera', camera), ('yolo', yolo)):
            with self.subTest(message_presentation=lab):
                self.assertIn(f"body.sc-{lab} #connection,body.sc-{lab} .sc-head-status .sc-runtime-badge{{display:none!important}}", page)
                self.assertNotIn(f"body.sc-{lab} .sc-notice-host:not([hidden])::before", page)
                self.assertNotIn(f"body.sc-{lab} .sc-experiment-status{{", page)
                self.assertIn(
                    'function ensureCameraSimulationBadge()' if lab == 'camera'
                    else 'function ensureYoloSimulationBadge()', page)

        for token in (
            'function renderCameraInfrastructure(s)',
            'setInfrastructureMessage("camera-runtime"',
            'setInfrastructureMessage("camera-scene"',
            'setInfrastructureMessage("camera-rgb-stream"',
            'setInfrastructureMessage("camera-apriltag-pipeline"',
            'function renderCameraExperimentStatus(sweep)',
            'renderCameraExperimentStatus(sweep)',
            'runtime_contract',
            'checks.rgb_camera_stream',
            'checks.apriltag_pipeline',
        ):
            with self.subTest(camera_adapter=token):
                self.assertIn(token, camera)
        for token in (
            'function renderYoloInfrastructure(s)',
            'setInfrastructureMessage("yolo-runtime"',
            'setInfrastructureMessage("yolo-image-bridge"',
            'setInfrastructureMessage("yolo-camera-stream"',
            'function renderYoloExperimentStatus(w)',
            'renderYoloExperimentStatus(w)',
            'runtime_contract',
            'checks.camera_stream',
            'tasks.capture?.running',
            'tasks.train?.running',
        ):
            with self.subTest(yolo_adapter=token):
                self.assertIn(token, yolo)

        self.assertIn('body.sc-camera .sc-infrastructure-panel', camera)
        self.assertIn('body.sc-yolo .sc-infrastructure-panel', yolo)
        self.assertIn('body > .sc-actionbar :is(.sc-experiment-status,.sc-action-status,.action-status)', camera)
        self.assertIn('body > .sc-actionbar :is(.sc-experiment-status,.sc-action-status,.action-status)', yolo)
        self.assertIn('function ensureCameraSimulationBadge()', camera)
        self.assertIn('function ensureYoloSimulationBadge()', yolo)
        self.assertIn("health.classList.remove('sc-infrastructure-message','sc-status-message')", camera)
        self.assertIn('camera-simulation-badge', camera)
        self.assertIn('yolo-simulation-badge', yolo)
        self.assertIn("setInfrastructureMessage(\"camera-scene\"", camera)

        # Both standalone pages retain the canonical shared component/layout bundles.
        for relative in ('camera_lab/web/index.html', 'yolo_lab/web/index.html'):
            path = ROOT / 'tools/labs' / relative
            with self.subTest(page=relative):
                html = path.read_text(encoding='utf-8')
                self.assertEqual(expected_for(path, html), html)

    def test_mobility_and_odometry_follow_message_ownership_contract(self):
        mobility = (ROOT / 'tools/labs/mobility_lab/web/index.html').read_text(encoding='utf-8')
        odometry = (ROOT / 'tools/labs/odometry_lab/web/dashboard.html').read_text(encoding='utf-8')
        odometry_handler = (ROOT / 'tools/labs/odometry_lab/http_api.py').read_text(encoding='utf-8')
        css = (ROOT / 'tools/labs/shared/lab_components.css').read_text(encoding='utf-8')

        self.assertIn('data-sc-message-prototype="shared"', mobility)
        self.assertIn('data-sc-message-prototype="shared"', odometry)
        self.assertNotIn('id="actionError"', mobility)
        self.assertNotIn('id="error"', odometry)

        # Match Performance Lab's direct two-child action-bar status structure.
        for source in (mobility, odometry):
            with self.subTest(page='Mobility' if source is mobility else 'Odometry'):
                self.assertIn('stage.className="sc-experiment-heading"', source)
                self.assertIn('detail.className="sc-experiment-detail"', source)
                self.assertIn('slot.replaceChildren(stage,detail)', source)
                self.assertIn('id="top-status"', source)
                self.assertIn('scrobot:components-ready', source)
                self.assertIn('sc-contextual-message', source)

        # Mobility health messages are keyed from its existing status snapshot.
        self.assertIn("setInfrastructureMessage('mobility-runtime'", mobility)
        self.assertIn("setInfrastructureMessage('mobility-restarting'", mobility)
        self.assertIn("setInfrastructureMessage('mobility-ground-truth'", mobility)
        self.assertIn('Wheel feedback online', mobility)

        # ODOMETRY's served dashboard owns UI routing; the status endpoint is unchanged.
        self.assertIn('read_web_asset(HERE/"index.html")', odometry_handler)
        self.assertIn("setInfrastructureMessage('odometry-runtime'", odometry)
        self.assertIn("setInfrastructureMessage('odometry-restarting'", odometry)
        self.assertIn("setInfrastructureMessage('odometry-required-streams'", odometry)
        self.assertIn("setInfrastructureMessage('odometry-runtime-readiness'", odometry)
        self.assertIn('last_age_wall_s', odometry)
        self.assertIn('s.published_match', odometry)
        self.assertNotIn('odometry-published-config', odometry)
        self.assertIn("window.SCROBOT.notify(msg,severity)", odometry)
        self.assertIn("window.SCROBOT.notify(msg,severity)", mobility)

        # The same visual treatment is shared by both opt-in pages.
        self.assertIn('body:is(.sc-mobility,.sc-odometry) .sc-infrastructure-panel', css)
        self.assertIn('body:is(.sc-mobility,.sc-odometry) .sc-notice-host', css)
        self.assertIn('body:is(.sc-mobility,.sc-odometry) .sc-contextual-message', css)
        self.assertIn('min-width:245px;max-width:440px;margin:0', css)
        self.assertIn('.sc-experiment-status[data-state="running"] .sc-experiment-heading', css)
        self.assertNotIn('[data-sc-experiment-title]', css)
        actionbar_text = css.split(
            'body > .sc-actionbar :is(.sc-experiment-status,.sc-action-status,.action-status) > :first-child {',
            1,
        )[1].split('}', 1)[0]
        actionbar_detail = css.split(
            'body > .sc-actionbar :is(.sc-experiment-status,.sc-action-status,.action-status) > :nth-child(n+2) {',
            1,
        )[1].split('}', 1)[0]
        self.assertIn('font-weight:650!important', actionbar_text)
        self.assertIn('font-weight:400!important', actionbar_detail)
        self.assertNotIn('data-sc-experiment-lines="true"', css)

        # No accidental code path or new source of truth is added to Odometry web/app.js.
        unused = (ROOT / 'tools/labs/odometry_lab/web/app.js').read_text(encoding='utf-8')
        self.assertNotIn('odometry-required-streams', unused)

    def test_actionbar_status_divider_is_shared_across_labs(self):
        css = (ROOT / 'tools/labs/shared/lab_components.css').read_text()
        desktop = css.split(
            'body > .sc-actionbar :is(.sc-experiment-status,.sc-action-status,.action-status) {',
            1,
        )[1].split('}', 1)[0]
        mobile_section = css.split(
            '/* Narrow viewports use the same status slot above a horizontally scrollable action row. */',
            1,
        )[1]
        mobile = mobile_section.split(
            'body > .sc-actionbar :is(.sc-experiment-status,.sc-action-status,.action-status) {',
            1,
        )[1].split('}', 1)[0]
        performance = css.split('body.sc-performance .sc-experiment-status {', 1)[1].split('}', 1)[0]

        self.assertIn('border-right:1px solid var(--sc-line,#344457)!important', desktop)
        self.assertIn('padding:0 12px 0 0!important', desktop)
        self.assertIn('border-right:0!important', mobile)
        self.assertIn('border-bottom:1px solid var(--sc-line,#344457)!important', mobile)
        self.assertNotIn('border-right', performance)

        # Standalone pages generate the footer through the shared layout adapter.
        layout = (ROOT / 'tools/labs/shared/lab_layout.js').read_text()
        self.assertIn("el('footer','sc-actionbar')", layout)
        for path in INLINE:
            with self.subTest(standalone=path):
                html = path.read_text(encoding='utf-8')
                self.assertIn('id="scrobot-layout"', html)
                self.assertEqual(expected_for(path, html), html)

        # Mission and the three native Nav2 pages declare their own footer,
        # but use the same .sc-actionbar selector and shared stylesheet.
        native_pages = (
            ROOT / 'tools/labs/mission_lab/web/index.html',
            ROOT / 'tools/labs/nav2_lab/planning/web/index.html',
            ROOT / 'tools/labs/nav2_lab/tracking/web/index.html',
            ROOT / 'tools/labs/nav2_lab/integration/web/index.html',
        )
        for path in native_pages:
            with self.subTest(native=path):
                html = path.read_text(encoding='utf-8')
                self.assertIn('class="actionbar sc-actionbar"', html)

    def test_components_do_not_issue_ros_or_setting_requests(self):
        js = (ROOT / 'tools/labs/shared/lab_components.js').read_text()
        self.assertNotIn('fetch(', js)
        self.assertNotIn('XMLHttpRequest', js)
        self.assertIn('scrobot.lab.descriptions.v1', js)
        self.assertIn('sc-topic-table', js)
        self.assertIn('sc-log-controls', js)
        self.assertIn('sc-action-cluster', js)

if __name__ == '__main__':
    unittest.main()
