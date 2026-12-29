#!/usr/bin/env python3
"""SCROBOT Laboratory Hub: one local entrypoint, on-demand isolated labs.

Usage from the workspace root:
    python3 tools/labs/lab_hub/server.py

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

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.labs.lab_hub.backend.service import Hub
from tools.labs.lab_hub.runtime import Busy, Runtime
from tools.labs.lab_hub.http_api import Handler
from tools.labs.shared.processes import install_sigterm_handler


def main():
    parser = argparse.ArgumentParser(description='SCROBOT Lab Hub')
    parser.add_argument('--port', type=int, default=8760)
    parser.add_argument('--no-browser', action='store_true')
    options = parser.parse_args()
    install_sigterm_handler()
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
