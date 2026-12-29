#!/usr/bin/env python3
"""SCROBOT Mesh Lab: native Gazebo inspection + optional RViz + benchmarks."""
from __future__ import annotations

import argparse
from collections import deque
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time
from urllib.parse import urlparse
import webbrowser
import sys

# Allow direct invocation: python3 tools/labs/mesh_lab/server.py
if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from tools.labs.mesh_lab.backend.runtime import Runtime as _Runtime, WORLD_FILE, HTML_FILE, RESULT_DIR, WORLD_NAME, local_environment, proc_stats, pid_and_descendants


class Runtime(_Runtime):
    """Compatibility constructor retaining the legacy result-directory override."""
    def __init__(self, root, launch=True, result_dir=None, *, subscribe_stats=True):
        super().__init__(root, launch=launch, result_dir=RESULT_DIR if result_dir is None else result_dir, subscribe_stats=subscribe_stats)


# Compatibility export for existing launchers and imports.
from tools.labs.mesh_lab.http_api import Handler
from tools.labs.shared.processes import install_sigterm_handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8771)
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--attach", action="store_true",
                        help="Dashboard only: connect to an existing Gazebo world")
    args = parser.parse_args()
    install_sigterm_handler()
    if not 1024 <= args.port <= 65535:
        parser.error("Port must be between 1024 and 65535")
    # Separate the dashboard subscriber and explicitly started simulation
    # from any production/default Gazebo partition.
    os.environ.setdefault("GZ_PARTITION", f"scrobot_mesh_{os.getuid()}")
    if not WORLD_FILE.is_file():
        parser.error(f"Source world not found: {WORLD_FILE}")
    with tempfile.TemporaryDirectory(prefix="scrobot_mesh_lab_") as folder:
        # Import here to make the rest of the module unit-testable off workstation.
        lab = Runtime(Path(folder), launch=False)
        Handler.lab = lab
        server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
        address = f"http://127.0.0.1:{args.port}"
        print("SCROBOT Mesh Lab:", address, flush=True)
        if not args.no_browser:
            webbrowser.open_new_tab(address)
        try:
            server.serve_forever(poll_interval=.5)
        except KeyboardInterrupt:
            pass
        finally:
            server.server_close()
            lab.stop()


if __name__ == "__main__":
    main()
