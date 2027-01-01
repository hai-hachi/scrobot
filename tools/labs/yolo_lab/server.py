#!/usr/bin/env python3
"""Independent SCROBOT YOLO Lab: shared camera settings, calibrated court, shuttles.

Initial stage implements actual Gazebo inspection, raw RGB/depth monitoring,
camera/Yolo YAML persistence and GUI. Dataset capture, automated labels,
training and evaluation are deliberately NOT wired until their workflow is
reviewed; the dashboard identifies this boundary.
"""
from __future__ import annotations

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import webbrowser
from urllib.parse import urlsplit, parse_qs

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from yolo_lab.backend.runtime import Lab, ROOT, OUTPUT, CAMERA_METER, terminate, tail
from yolo_lab.backend.http_api import Handler
from shared.processes import install_sigterm_handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8770)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    install_sigterm_handler()
    lab = Lab()
    httpd = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    httpd.RequestHandlerClass.lab = lab
    print(f"SCROBOT YOLO Lab: http://127.0.0.1:{args.port}", flush=True)
    print("ROS_DOMAIN_ID=83 (isolated); Camera, Scene, Dataset & Labels, Train, Compare Models", flush=True)
    print("Training requires Ultralytics; a checkpoint must be imported explicitly.", flush=True)
    if not args.no_browser:
        webbrowser.open_new_tab(f"http://127.0.0.1:{args.port}")
    try:
        httpd.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
        lab.stop()


if __name__ == "__main__":
    main()
