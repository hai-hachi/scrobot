#!/usr/bin/env python3
"""Standalone Camera Lab: Gazebo + RGB/depth ROS image bridge + CPU meters.

Nothing from the previous Perception Labs is imported or launched.
"""
from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse
from datetime import datetime, timezone
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
import webbrowser

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
# Direct `python3 server.py` runs need the system PyYAML package ahead of ROS
# vendor paths, just like start.sh. Keep the sourced ROS paths after it.
_SYSTEM_PYTHON_PACKAGES = Path("/usr/lib/python3/dist-packages")
if _SYSTEM_PYTHON_PACKAGES.is_dir():
    _system_path = str(_SYSTEM_PYTHON_PACKAGES)
    sys.path.insert(0, _system_path)
    _python_paths = [
        item for item in os.environ.get("PYTHONPATH", "").split(os.pathsep)
        if item and item != _system_path
    ]
    # Child processes (including tag generation and the pose worker) inherit
    # the same preferred system YAML path as this direct server invocation.
    os.environ["PYTHONPATH"] = os.pathsep.join([_system_path, *_python_paths])
from camera_lab.backend import runtime as _runtime
from camera_lab.backend.runtime import Lab, proc_tree, usage, stop_process
from camera_lab.backend.http_api import Handler
from shared.processes import install_sigterm_handler


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=8769)
    parser.add_argument("--open-browser", action="store_true",
                        help="Deprecated: browser opens a new tab by default")
    # Retain backwards compatibility with older lab start commands.
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    install_sigterm_handler()
    if not shutil.which("gz") or not shutil.which("ros2"):
        raise SystemExit("Source ROS Jazzy + install/setup.bash and install Gazebo Harmonic first")
    lab = Lab()
    web = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    web.lab = lab
    url = f"http://127.0.0.1:{args.port}"
    print("SCROBOT Camera Lab: " + url, flush=True)
    # Avoid browser-side Crashpad / Opera GX warnings on routine lab startup.
    # Browser launch is optional: the HTTP server works independently.
    if not args.no_browser:
        try:
            webbrowser.open_new_tab(url)
        except Exception as exc:
            print(f"Browser could not open automatically: {exc}\nOpen {url} manually.",
                  file=sys.stderr)
    try:
        web.serve_forever(poll_interval=.3)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            lab.stop()
        except Exception as exc:
            # Report incomplete process cleanup, but always release the HTTP
            # listener. The process-group recovery code keeps the lab-owned
            # process handles available for an explicit retry before exit.
            print(f"Camera Lab shutdown cleanup failed: {exc}", file=sys.stderr)
        finally:
            try:
                lab.close()
            except Exception as exc:
                print(f"Camera Lab helper shutdown failed: {exc}", file=sys.stderr)
            web.server_close()


if __name__ == "__main__":
    main()
