#!/usr/bin/env python3
"""SCROBOT Gazebo Harmonic Lighting Lab web backend.

Opening the workspace serves the dashboard only. The simulation is started
explicitly from the lab UI. Each workspace uses its own Gazebo Transport
partition; the original badminton_court.sdf is never edited.
"""
from __future__ import annotations

import argparse
from collections import deque
import copy
import hashlib
import io
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse
import webbrowser

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lighting_lab.backend.runtime import (
    Lab, GazeboAdapter, quaternion_from_yaw_pitch, configure_warp_safe_network,
    SOURCE, HTML, LAB_CONFIG, PRESSTS, CAMERAS, INSPECTION_PROFILES,
    default_settings, read_lab_config, checked_lights, checked_colors, checked_venue,
)
from lighting_lab.http_api import Handler
from shared.processes import install_sigterm_handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--attach", action="store_true",
                        help="Attach to an already running lighting-lab world")
    parser.add_argument("--preset", type=Path, default=None)
    parser.add_argument("--inspection-profile", choices=tuple(INSPECTION_PROFILES),
                        default=None, help="Actual Gazebo inspector sensor quality")
    parser.add_argument("--robot-visual-mode", choices=("full", "simple", "none"),
                        default=None, help="Lab robot rendering only; physics unchanged")
    parser.add_argument("--depth-camera", action="store_true",
                        help="Also render the 848x480 D435i depth sensor (off by default)")
    args = parser.parse_args()
    install_sigterm_handler()
    configure_warp_safe_network()
    # Keep telemetry and marker requests isolated from an existing production
    # or default Gazebo instance while the workspace backend is idle.
    os.environ.setdefault("GZ_PARTITION", f"scrobot_lighting_{os.getuid()}")
    print(
        "WARP-safe local transport: GZ_IP=127.0.0.1; "
        "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST (applied every run)",
        flush=True
    )
    if not 1024 <= args.port <= 65535:
        parser.error("port must be 1024..65535")
    settings = default_settings()
    # Versioned calibration YAML is the default for every launch. JSON
    # experiment presets (if provided) take precedence for that session.
    try:
        settings.update(read_lab_config(LAB_CONFIG))
    except (ValueError, OSError, RuntimeError) as exc:
        parser.error(str(exc))
    if args.preset:
        settings.update(json.loads(args.preset.read_text())["settings"])
    if args.inspection_profile is not None:
        settings["inspection_profile"] = args.inspection_profile
    if args.robot_visual_mode is not None:
        settings["robot_visual_mode"] = args.robot_visual_mode
    settings["enable_depth_camera"] = bool(args.depth_camera)
    settings["lights"] = checked_lights(settings.get("lights", {}))
    settings["colors"] = checked_colors(settings.get("colors", {}))
    settings["venue"] = checked_venue(settings.get("venue", {}))
    if not SOURCE.is_file():
        parser.error("Missing source world: " + str(SOURCE))
    with tempfile.TemporaryDirectory(prefix="scrobot_lighting_lab_") as tmp:
        lab = Lab(settings, not args.attach, Path(tmp), SOURCE, auto_start=False)
        Handler.lab = lab
        server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
        url = f"http://127.0.0.1:{args.port}"
        print("SCROBOT lighting lab:", url, flush=True)
        print("Simulation: stopped (use Start Simulation in the workspace)", flush=True)
        if not args.no_browser:
            webbrowser.open_new_tab(url)
        try:
            server.serve_forever(poll_interval=0.4)
        except KeyboardInterrupt:
            pass
        finally:
            server.server_close()
            lab.close()


if __name__ == "__main__":
    main()
