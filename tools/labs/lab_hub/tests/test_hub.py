"""Offline Hub contracts: no ROS/Gazebo needed; no production settings written."""
from __future__ import annotations
import json
from http.server import ThreadingHTTPServer
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from tools.labs.lab_hub.catalog import BY_KEY, GROUPS, Lab, catalog, ROOT
from tools.labs.lab_hub.profiles import Profiles
from tools.labs.lab_hub.runs import Runs
from tools.labs.lab_hub.runtime import Runtime, Busy
from tools.labs.shared.python_env import lab_python_environment
from tools.labs.shared.runtime_status import runtime_status
from tools.labs.lab_hub.server import Handler, Hub
from tools.labs.lab_hub import speed as hub_speed
from tools.labs.shared import lab_configs, sim_speed
from tools.labs.mission_lab.http_api import Handler as MissionHandler
from tools.labs.performance_lab.settings import DEFAULTS as PERFORMANCE_DEFAULTS, validate as validate_performance


class CatalogTests(unittest.TestCase):
    def test_lab_catalog_and_unique_ports(self):
        self.assertEqual(GROUPS, ('World', 'Robot', 'Perception', 'Navigation'))
        self.assertEqual(len(BY_KEY), 9)
        self.assertEqual(len({x.port for x in BY_KEY.values()}), 9)
        self.assertEqual({path for _, path in BY_KEY['nav2'].pages}, {'/', '/tracker', '/integration'})
        mission = BY_KEY['mission']
        self.assertEqual(mission.port, 8775)
        self.assertEqual(mission.entrypoint, 'tools/labs/mission_lab/server.py')
        self.assertEqual(tuple(title for title, _ in mission.pages), ('Setup', 'Live Run', 'Results'))
        self.assertEqual(mission.configs, ('mission',))
        for x in BY_KEY.values():
            self.assertTrue((ROOT/x.entrypoint).is_file())


class ProfileTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.profiles = Profiles(root=self.root)
        self.production = self.root/'src/scrobot_navigation/config/nav2_params.yaml'
        self.production.parent.mkdir(parents=True)
        self.production.write_text('sentinel: production-untouched\n')
        self.camera = self.profiles.files['camera']
        self.camera.parent.mkdir(parents=True)
        self.camera.write_text('schema_version: 1\nlab: camera\nsettings:\n  color_fps: 15\n')
        self.lighting = self.profiles.files['lighting']
        self.lighting.write_text('lights: {}\ncolors: {}\nvenue: {}\n')

    def tearDown(self):
        self.tmp.cleanup()

    def test_capture_diff_apply_backup(self):
        profile = self.profiles.capture('Validated camera')
        self.assertEqual(profile['count'], 2)
        snapshot = profile['id']
        self.camera.write_text('schema_version: 1\nlab: camera\nsettings:\n  color_fps: 30\n')
        diff = self.profiles.diff(snapshot)
        changed = [x for x in diff['changes'] if x['changed']]
        self.assertEqual([x['key'] for x in changed], ['camera'])
        with self.assertRaises(ValueError):
            self.profiles.apply(snapshot, ['camera'], {'camera': changed[0]['current_sha256']}, confirm=False)
        with self.assertRaises(ValueError):
            self.profiles.apply(snapshot, ['camera'], {'camera': changed[0]['current_sha256']}, confirm=True, session_running=True)
        result = self.profiles.apply(snapshot, ['camera'], {'camera': changed[0]['current_sha256']}, confirm=True)
        self.assertIn('color_fps: 15', self.camera.read_text())
        self.assertEqual(result['production_modified'], False)
        backup = self.root/result['backup']/'camera.yaml'
        self.assertIn('color_fps: 30', backup.read_text())
        self.assertEqual(self.production.read_text(), 'sentinel: production-untouched\n')
        self.assertEqual(self.profiles.diff(snapshot)['changes'][0]['changed'], False)

    def test_changed_since_preview_rejected(self):
        pid = self.profiles.capture('Baseline')['id']
        preview = self.profiles.diff(pid)['changes'][0]
        self.camera.write_text('schema_version: 1\nlab: camera\nsettings: {x: 2}\n')
        with self.assertRaisesRegex(ValueError, 'changed since preview'):
            self.profiles.apply(pid, ['camera'], {'camera': preview['current_sha256']}, confirm=True)

    def test_rejects_malformed_and_unknown_keys(self):
        self.camera.write_text('not_an_owned_lab_schema: true\n')
        with self.assertRaises(ValueError):
            self.profiles.capture('bad')
        with self.assertRaises(ValueError):
            self.profiles.diff('../traverse')


class RunsTests(unittest.TestCase):
    def test_index_preview_and_no_cross_lab_paths(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            one = root/'evaluation_results/nav2_lab/tracking'
            one.mkdir(parents=True)
            (one/'trial.json').write_text(json.dumps({'rmse_goal_m': 0.25, 'samples': list(range(35))}))
            (one/'raw.png').write_bytes(b'fake')
            runs = Runs(root, extra_root=root/'nope')
            rows = runs.list('nav2')
            self.assertEqual(len(rows), 1)
            data = runs.detail('nav2', rows[0]['id'])
            self.assertEqual(data['preview']['rmse_goal_m'], 0.25)
            self.assertIn('items', data['preview']['samples'])
            with self.assertRaises(ValueError):
                runs.detail('nav2', '../secret')
            with self.assertRaises(ValueError):
                runs.list('../../etc')


class PerformanceSpeedTests(unittest.TestCase):
    def test_performance_rtf_uses_its_existing_lab_yaml(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            performance_yaml = root/'performance_lab.yaml'
            shared_yaml = root/'simulation_speed.yaml'
            with (patch.dict(lab_configs.FILES, {'performance': performance_yaml}),
                  patch.object(sim_speed, 'FILE', shared_yaml)):
                original = dict(PERFORMANCE_DEFAULTS)
                original['duration_s'] = 120
                lab_configs.save('performance', original, validator=validate_performance)
                self.assertEqual(hub_speed.get('performance'), original['max_rtf'])
                self.assertEqual(hub_speed.save('performance', 0.5), 0.5)
                after = lab_configs.read('performance')
                self.assertEqual(after['max_rtf'], 0.5)
                self.assertEqual(after['duration_s'], 120)
                self.assertFalse(shared_yaml.exists())
                # Native Performance Lab and Hub read the same RTF value.
                self.assertEqual(hub_speed.get('performance'), 0.5)
                self.assertEqual(hub_speed.get('nav2'), 0.25)
                self.assertEqual(hub_speed.save('nav2', 0.4), 0.4)
                self.assertEqual(hub_speed.get('performance'), 0.5)
                self.assertEqual(sim_speed.read_all()['nav2'], 0.4)

    def test_hub_status_includes_performance_without_error(self):
        with tempfile.TemporaryDirectory() as tmp:
            performance_yaml = Path(tmp)/'performance_lab.yaml'
            with patch.dict(lab_configs.FILES, {'performance': performance_yaml}):
                state = Hub(root=Path(tmp)).status()
                self.assertEqual(set(state['speed']), set(BY_KEY))
                self.assertEqual(state['speed']['performance'], PERFORMANCE_DEFAULTS['max_rtf'])


class RuntimeTests(unittest.TestCase):
    def test_child_environment_includes_both_lab_package_roots(self):
        inherited = os.pathsep.join(("/opt/ros/jazzy/lib/python3.12/site-packages", "/custom/python"))
        with patch.dict(os.environ, {"PYTHONPATH": inherited}):
            env = lab_python_environment(ROOT)
        entries = env["PYTHONPATH"].split(os.pathsep)
        self.assertEqual(entries[:2], [str(ROOT / "tools" / "labs"), str(ROOT)])
        self.assertIn("/opt/ros/jazzy/lib/python3.12/site-packages", entries)
        self.assertIn("/custom/python", entries)

    def test_start_probe_and_stop_only_owned_group(self):
        with tempfile.TemporaryDirectory() as tmp:
            with socket.socket() as sock:
                sock.bind(('127.0.0.1', 0)); port = sock.getsockname()[1]
            spec = Lab('testlocal','Mock','World',port,'tools/labs/lab_hub/server.py',(('Mock','/'),),(),'Mock')
            def fake_spawn(command, **kwargs):
                return subprocess.Popen([sys.executable, '-m', 'http.server', str(port), '--bind', '127.0.0.1'], **kwargs)
            with patch.dict(BY_KEY, {'testlocal': spec}):
                runtime = Runtime(Path(tmp)/'logs', spawn=fake_spawn)
                try:
                    initial = runtime.start('testlocal')
                    self.assertEqual(initial['state'], 'starting')
                    self.assertEqual(initial['runtime_contract']['state'], 'starting')
                    for _ in range(50):
                        current = runtime.status()
                        if current['ready']:
                            break
                        time.sleep(.03)
                    ready = runtime.status()
                    self.assertTrue(ready['ready'])
                    self.assertEqual(ready['runtime_contract']['state'], 'ready')
                    self.assertTrue(ready['runtime_contract']['process']['managed'])
                    self.assertTrue(ready['runtime_contract']['readiness']['checks']['http_server']['ready'])
                    self.assertEqual(runtime.start('testlocal')['lab'], 'testlocal')
                    stopped = runtime.stop()
                    self.assertEqual(stopped['state'], 'stopped')
                    self.assertEqual(stopped['runtime_contract']['state'], 'stopped')
                    self.assertFalse(runtime.running())
                finally:
                    runtime.close()

    def test_existing_port_must_not_be_stopped(self):
        with tempfile.TemporaryDirectory() as tmp:
            sock = socket.socket();sock.bind(('127.0.0.1', 0));sock.listen(1)
            try:
                port = sock.getsockname()[1]
                with patch.dict(BY_KEY, {'busytest': Lab('busytest','Busy','World',port,'fake.py',(),(),'busy')}):
                    runtime = Runtime(Path(tmp)/'logs')
                    with self.assertRaises(Busy):
                        runtime.start('busytest')
                    self.assertFalse(runtime.running())
            finally:
                sock.close()


class SharedComponentAssetTests(unittest.TestCase):
    def test_hub_uses_canonical_shell_and_a_distinct_session_toolbar(self):
        html = (ROOT/'tools/labs/lab_hub/web/index.html').read_text()
        self.assertEqual(html.count('<header class="sc-masthead">'), 1)
        self.assertEqual(html.count('<div class="sc-shell">'), 1)
        self.assertEqual(html.count('<main class="sc-content">'), 1)
        self.assertIn('<aside class="sidebar sc-sidebar"', html)
        self.assertIn('<div id="hub-view-root">', html)
        self.assertIn('<footer class="sc-hub-toolbar"', html)
        self.assertNotIn('<footer class="actionbar"', html)
        self.assertNotIn('<main class="main">', html)
        self.assertNotIn('<div class="content">', html)
        self.assertNotIn('class="content"', html)
        hub_style = (ROOT/'tools/labs/lab_hub/web/style.css').read_text()
        self.assertNotIn('--hub-header-height', hub_style)
        self.assertIn('var(--sc-masthead-height,71px)', hub_style)
        self.assertLess(html.index('<body>'), html.index('<header class="sc-masthead">'))
        self.assertLess(html.index('</header>'), html.index('<div class="sc-shell">'))
        main = html.split('<main class="sc-content">', 1)[1].split('</main>', 1)[0]
        self.assertIn('<div id="hub-view-root">', main)

    def test_hub_can_serve_shared_components(self):
        entry = (ROOT/'tools/labs/lab_hub/web/index.html').read_text()
        self.assertIn('/lab-components.js', entry)
        self.assertIn('/lab-components.css', entry)
        server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            for route, filename in (('/lab-components.js', 'lab_components.js'),
                                    ('/lab-components.css', 'lab_components.css')):
                with urlopen(f'http://127.0.0.1:{server.server_port}' + route) as response:
                    self.assertEqual(response.read(), (ROOT/'tools/labs/shared'/filename).read_bytes())
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=3)


class MissionFrontendAssetTests(unittest.TestCase):

    def test_mission_lab_serves_nav2_stylesheet_and_shared_assets(self):
        class RuntimeStub:
            def status(self):
                return {
                    'state': 'stopped', 'ros_domain_id': 81,
                    'gazebo_partition': 'mission-test',
                    'runtime_contract': runtime_status(None),
                }
            def log(self):
                return ''

        MissionHandler.runtime = RuntimeStub()
        server = ThreadingHTTPServer(('127.0.0.1', 0), MissionHandler)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            base = f'http://127.0.0.1:{server.server_port}'
            routes = (
                ('/style.css', ROOT/'tools/labs/nav2_lab/planning/web/style.css'),
                ('/lab-components.js', ROOT/'tools/labs/shared/lab_components.js'),
                ('/lab-components.css', ROOT/'tools/labs/shared/lab_components.css'),
                ('/court-map.js', ROOT/'tools/labs/shared/court_map.js'),
                ('/lab-rtf.js', ROOT/'tools/labs/nav2_lab/shared/rtf_control.js'),
            )
            for route, source in routes:
                with urlopen(base + route) as response:
                    self.assertEqual(response.read(), source.read_bytes(), route)
            with urlopen(base + '/') as response:
                html = response.read().decode()
            self.assertIn('class="planner-lab mission-lab"', html)
            self.assertIn('data-rtf-scope="Mission Lab"', html)
            self.assertIn('src="/lab-rtf.js"', html)
            self.assertNotIn('id="lab-rtf-slider"', html)
            self.assertIn('/mission-style.css', html)
            mission_app = (ROOT/'tools/labs/mission_lab/web/app.js').read_text()
            self.assertIn('window.SCCourtMap.toPixel(x,y,venue)', mission_app)
            mission_style = (ROOT/'tools/labs/mission_lab/web/style.css').read_text()
            self.assertNotIn('padding-inline:24px', mission_style)
            self.assertNotIn('min-height:56px', mission_style)
            self.assertNotIn('padding:8px 18px', mission_style)
            self.assertIn('padding:var(--sc-space-sm)', mission_style)
            self.assertIn('</div>\n<footer class="actionbar sc-actionbar">', html)
            with urlopen(base + '/api/status') as response:
                payload = json.load(response)
                self.assertEqual(payload['runtime']['state'], 'stopped')
                self.assertEqual(payload['runtime_contract']['state'], 'stopped')
            with urlopen(base + '/api/sim-speed') as response:
                speed = json.load(response)
                self.assertGreaterEqual(speed['max_rtf'], 0.10)
                self.assertLessEqual(speed['max_rtf'], 1.00)
            with patch('tools.labs.mission_lab.http_api.save_speed', return_value=0.5) as save_speed:
                payload = json.dumps({'max_rtf': 0.5}).encode()
                request = Request(base + '/api/sim-speed', data=payload,
                    headers={'Content-Type':'application/json', 'Origin':base}, method='POST')
                with urlopen(request) as response:
                    self.assertEqual(json.load(response)['max_rtf'], 0.5)
                save_speed.assert_called_once_with('mission', 0.5)
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=3)




class HandlerTests(unittest.TestCase):
    def test_browsing_does_not_spawn_and_mutations_reject_unsafe_requests(self):
        with tempfile.TemporaryDirectory() as tmp:
            Handler.hub = Hub(root=Path(tmp))
            server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
            thread = threading.Thread(target=server.serve_forever, daemon=True);thread.start()
            url = f'http://127.0.0.1:{server.server_port}'
            try:
                with urlopen(url+'/api/catalog') as resp:
                    self.assertEqual(len(json.load(resp)['labs']), 9)
                self.assertFalse(Handler.hub.runtime.running())
                with urlopen(url+'/api/status') as resp:
                    self.assertEqual(set(json.load(resp)['speed']), set(BY_KEY))
                with self.assertRaises(HTTPError) as ctx:
                    urlopen(Request(url+'/api/lab/stop', data=b'{}', headers={'Content-Type':'application/json'}, method='POST'))
                self.assertEqual(ctx.exception.code, 403)
                with self.assertRaises(HTTPError) as ctx:
                    urlopen(Request(url+'/api/lab/stop', data=b'{}', headers={'X-SCROBOT-HUB':'1','Content-Type':'application/json','Origin':'https://evil.example'}, method='POST'))
                self.assertEqual(ctx.exception.code, 403)
                self.assertFalse(Handler.hub.runtime.running())
            finally:
                server.shutdown();server.server_close();thread.join(timeout=3)

if __name__ == '__main__':
    unittest.main()
