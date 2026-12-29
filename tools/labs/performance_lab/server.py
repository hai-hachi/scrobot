#!/usr/bin/env python3
"""SCROBOT full-stack Performance Lab: timing, sync audit and run comparisons.

Runs the genuine scrobot_bringup sim.launch.py. It never publishes calibration
or changes the production world: only a copied world has its RTF cap adjusted.
No automatic throttle of controller callbacks or artificial clock rewriting.
"""
from __future__ import annotations

import argparse
from datetime import datetime,timezone
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from urllib.parse import urlparse,unquote
import uuid
import webbrowser

if __package__ in (None,""):
    sys.path.insert(0,str(Path(__file__).resolve().parents[3]))

from tools.labs.performance_lab.backend.runtime import (
    Runtime, RUN_NAME, local_environment, summary_of_samples, kill_group,
    json_file, gpu_metrics, HERE, WEB, ACTIVE, ROOT, WORLD, RESULTS,
)
from tools.labs.performance_lab.http_api import Handler
from tools.labs.shared.processes import install_sigterm_handler


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--port",type=int,default=8774)
    p.add_argument("--no-browser",action="store_true")
    args=p.parse_args()
    install_sigterm_handler()
    Handler.lab=Runtime()
    server=ThreadingHTTPServer(("127.0.0.1",args.port),Handler)
    url=f"http://127.0.0.1:{args.port}"
    print("SCROBOT Performance Lab:",url,flush=True)
    if not args.no_browser:webbrowser.open_new_tab(url)
    try:server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:pass
    finally:
        Handler.lab.stop()
        server.server_close()


if __name__=="__main__":main()
