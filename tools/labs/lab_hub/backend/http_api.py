"""Lab HTTP transport; preserve existing endpoint contracts."""
from __future__ import annotations
from http.server import BaseHTTPRequestHandler
from pathlib import Path
from urllib.parse import urlparse, urlsplit, parse_qs, unquote
import json
import os
import subprocess
import time
import threading
import re
from tools.labs.shared.browser_assets import browser_asset
from tools.labs.lab_hub.catalog import BY_KEY, catalog
from tools.labs.lab_hub.visual_preview import PAGES, preview
from tools.labs.lab_hub.provenance import production_status
from tools.labs.lab_hub.runtime import Busy
from tools.labs.lab_hub.speed import save as save_speed
WEB = Path(__file__).resolve().parents[1] / 'web'
MAX_BODY = 32768

class Handler(BaseHTTPRequestHandler):
    hub: Hub = None
    server_version = 'SCROBOT-Hub/1.0'

    def log_message(self, *args):
        # Control-plane access logs are not mixed into managed Gazebo logs.
        return

    def _send(self, content: bytes, code=200, mime='application/json; charset=utf-8'):
        self.send_response(code)
        self.send_header('Content-Type', mime)
        self.send_header('Content-Length', str(len(content)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Referrer-Policy', 'same-origin')
        self.send_header('X-Frame-Options', 'SAMEORIGIN')
        self.end_headers()
        try:
            self.wfile.write(content)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def reply(self, data, code=200):
        self._send(json.dumps(data, ensure_ascii=False, allow_nan=False).encode('utf-8'), code)

    def _host_ok(self):
        host = self.headers.get('Host', '')
        return host in (f'127.0.0.1:{self.server.server_port}', f'localhost:{self.server.server_port}')

    def do_GET(self):
        if not self._host_ok():
            return self.reply({'error': 'Local host header required'}, 403)
        parsed = urlsplit(self.path)
        q = parse_qs(parsed.query, keep_blank_values=True)
        path = parsed.path
        try:
            if path.startswith('/visual/') and path[8:] in PAGES:
                return self._send(preview(path[8:]).encode('utf-8'), mime='text/html; charset=utf-8')
            if path == '/api/catalog':
                return self.reply(catalog())
            if path == '/api/status':
                return self.reply(self.hub.status())
            if path == '/api/configs':
                return self.reply({'files': self.hub.profiles.inventory(), 'production': production_status(self.hub.root)})
            if path == '/api/profiles':
                return self.reply({'profiles': self.hub.profiles.list()})
            if path == '/api/profile/diff':
                return self.reply(self.hub.profiles.diff(q.get('id', [''])[0]))
            if path == '/api/runs':
                lab = q.get('lab', [''])[0] or None
                return self.reply({'runs': self.hub.runs.list(lab=lab, limit=int(q.get('limit', ['80'])[0]))})
            if path == '/api/run/detail':
                return self.reply(self.hub.runs.detail(q.get('lab', [''])[0], q.get('id', [''])[0]))
            if path == '/api/logs':
                return self.reply({'text': self.hub.runtime.log()})
            if path in ('/', '/index.html'):
                path = '/index.html'
            asset = browser_asset(path)
            if asset:
                source, mime = asset
                return self._send(source.read_bytes(), mime=mime)
            if path in ('/index.html', '/app.js', '/style.css'):
                media = {'.html': 'text/html; charset=utf-8', '.css': 'text/css; charset=utf-8', '.js': 'text/javascript; charset=utf-8'}
                source = WEB / path.lstrip('/')
                return self._send(source.read_bytes(), mime=media[source.suffix])
            return self.reply({'error': 'Not found'}, 404)
        except (ValueError, FileNotFoundError, PermissionError) as exc:
            return self.reply({'error': str(exc)}, 400)
        except Exception as exc:
            return self.reply({'error': f'Internal Hub error: {type(exc).__name__}'}, 500)

    def do_POST(self):
        if not self._host_ok():
            return self.reply({'error': 'Local host header required'}, 403)
        host = self.headers.get('Host', '')
        origin = self.headers.get('Origin')
        if origin and origin not in (f'http://{host}',):
            return self.reply({'error': 'Cross-origin request rejected'}, 403)
        if self.headers.get('X-SCROBOT-HUB') != '1' or self.headers.get('Content-Type', '').split(';')[0].strip().lower() != 'application/json':
            return self.reply({'error': 'Hub JSON request header required'}, 403)
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if length <= 0 or length > MAX_BODY:
                return self.reply({'error': 'Invalid request length'}, 413)
            data = json.loads(self.rfile.read(length))
            if not isinstance(data, dict):
                raise ValueError('Expected a JSON object')
            path = urlsplit(self.path).path
            if path == '/api/visual/open-all':
                urls = [f'http://127.0.0.1:{self.server.server_port}/visual/{key}' for key in PAGES]
                opened = sum(bool(webbrowser.open_new_tab(url)) for url in urls)
                return self.reply({'opened': opened, 'urls': urls})
            if path == '/api/lab/start':
                return self.reply(self.hub.runtime.start(data.get('lab')))
            if path == '/api/lab/stop':
                return self.reply(self.hub.runtime.stop())
            if path == '/api/lab/restart':
                return self.reply(self.hub.runtime.restart(data.get('lab')))
            if path == '/api/profile/create':
                return self.reply(self.hub.profiles.capture(data.get('name', '')))
            if path == '/api/profile/apply':
                return self.reply(self.hub.profiles.apply(data.get('id'), data.get('keys'),
                                  data.get('expected'), confirm=data.get('confirm') is True,
                                  session_running=self.hub.runtime.running()))
            if path == '/api/speed/save':
                lab = data.get('lab')
                if lab not in BY_KEY:
                    raise ValueError('Unknown lab')
                result = save_speed(lab, data.get('value'))
                return self.reply({'max_rtf': result, 'restart_required': self.hub.runtime.status()['lab'] == lab and self.hub.runtime.running(),
                                   'note': 'Saved RTF cap; restart that lab simulator to apply it.'})
            return self.reply({'error': 'Not found'}, 404)
        except (ValueError, Busy, FileNotFoundError, PermissionError) as exc:
            return self.reply({'error': str(exc)}, 409 if isinstance(exc, Busy) else 400)
        except (json.JSONDecodeError, TypeError) as exc:
            return self.reply({'error': 'Invalid JSON request'}, 400)
        except Exception as exc:
            return self.reply({'error': f'Internal Hub error: {type(exc).__name__}'}, 500)

