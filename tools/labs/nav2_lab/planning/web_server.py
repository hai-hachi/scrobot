#!/usr/bin/env python3
"""SCROBOT Nav2 path-planning laboratory: local-only experiment orchestration."""
import argparse
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
import uuid
import webbrowser
from copy import deepcopy
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

LABS_ROOT = Path(__file__).resolve().parents[2]
if str(LABS_ROOT) not in sys.path:
    sys.path.insert(0, str(LABS_ROOT))
from shared.processes import install_sigterm_handler

from planning.backend.runtime import (
    Service, status_file, sanitize_log, log_tail, preflight,
    ProcessSampler, GPUSampler, running, interrupt, HERE, LAB, REPO,
    CONFIG, TEMPLATE, WEB, LAUNCH, RVIZ, WORLD, LANDMARKS,
    PRODUCTION_NAV2, PRODUCTION_PERCEPTION,
    TrackingService, IntegrationService,
)
from planning.http_api import Handler


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--port",type=int,default=8772)
    p.add_argument("--no-browser",action="store_true")
    a=p.parse_args()
    install_sigterm_handler()
    Handler.service=Service()
    Handler.tracking=TrackingService()
    Handler.integration=IntegrationService()
    server=ThreadingHTTPServer(("127.0.0.1",a.port),Handler)
    print(f"SCROBOT Nav2 Path Planning Lab: http://127.0.0.1:{a.port}",flush=True)
    if not a.no_browser:webbrowser.open_new_tab(f"http://127.0.0.1:{a.port}")
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:
        Handler.service.stop()
        Handler.tracking.stop()
        Handler.integration.stop()
        server.server_close()


if __name__=="__main__":main()
