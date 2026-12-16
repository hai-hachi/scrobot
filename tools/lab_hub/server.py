#!/usr/bin/env python3
"""SCROBOT Laboratory Hub: one local entrypoint, on-demand isolated labs.

Usage from the workspace root:
    python3 tools/lab_hub/server.py

The Hub itself never launches Gazebo, RViz or another lab at startup.
"""
from __future__ import annotations
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import sys
import threading
from urllib.parse import parse_qs, urlsplit
import webbrowser

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.shared.browser_assets import browser_asset
from tools.lab_hub.catalog import BY_KEY, catalog
from tools.lab_hub.visual_preview import PAGES, preview
from tools.lab_hub.profiles import Profiles
from tools.lab_hub.runs import Runs
from tools.lab_hub.provenance import production_status
from tools.lab_hub.runtime import Busy, Runtime
from tools.lab_hub.speed import get as get_speed, save as save_speed

WEB = Path(__file__).resolve().parent / 'web'
MAX_BODY = 32768


class Hub:
    def __init__(self, root: Path = ROOT):
        self.root = Path(root)
        self.results = self.root / 'evaluation_results/lab_hub'
        self.runtime = Runtime(self.results / 'logs')
        self.profiles = Profiles(root=self.root, results=self.results)
        self.runs = Runs(root=self.root)

    def status(self):
        status = self.runtime.status()
        status['speed'] = {lab: get_speed(lab) for lab in BY_KEY}
        status['workspace'] = {'ros_sourced': bool(os.getenv('AMENT_PREFIX_PATH')),
                               'ros_domain_id': os.getenv('ROS_DOMAIN_ID', 'default'),
                               'gazebo_partition': os.getenv('GZ_PARTITION', 'default')}
        return status


from tools.lab_hub.http_api import Handler


def main():
    parser = argparse.ArgumentParser(description='SCROBOT Lab Hub')
    parser.add_argument('--port', type=int, default=8760)
    parser.add_argument('--no-browser', action='store_true')
    options = parser.parse_args()
    Handler.hub = Hub()
    server = ThreadingHTTPServer(('127.0.0.1', options.port), Handler)
    server.daemon_threads = True
    url = f'http://127.0.0.1:{server.server_port}'
    print('SCROBOT Lab Hub:', url, flush=True)
    print('Lab processes launch only on request; use Stop to release the session.', flush=True)
    if not options.no_browser:
        try:
            webbrowser.open_new_tab(url)
        except Exception:
            print('Open manually:', url, flush=True)
    try:
        server.serve_forever(poll_interval=0.25)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        Handler.hub.runtime.close()


if __name__ == '__main__':
    main()
