#!/usr/bin/env python3
"""SCROBOT Mobility Lab: isolated floor-loaded Gazebo + web calibration GUI.

Usage, from a sourced ROS 2 Jazzy / SCROBOT workspace:
    python3 ~/scrobot_ws/tools/labs/mobility_lab/server.py

This is localhost only, makes no production URDF edits, and saves data under
~/scrobot_ws/evaluation_results/mobility_lab/.
"""
from __future__ import annotations

import sys
import argparse
import csv
from datetime import datetime, timezone
import io
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit
import webbrowser

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mobility_lab.backend.runtime import (
    Lab, HERE, OUTPUT, SETTINGS_PATH, PHYSICS, CSV_FIELDS,
    time_label, read_settings, write_settings, make_csv, shutil_which,
)
from mobility_lab.http_api import Handler
from shared.processes import install_sigterm_handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--attach", action="store_true",
                        help="Connect to already-running isolated Mobility Lab Gazebo")
    parser.add_argument("--ros-domain-id", type=int, default=77,
                        help="Isolated ROS_DOMAIN_ID (default 77; avoid the real robot's domain)")
    args = parser.parse_args()
    install_sigterm_handler()
    if not 0 <= args.ros_domain_id <= 232:
        parser.error("--ros-domain-id must be in [0,232]")
    # Both the browser's ROS2 node and its launched Gazebo/bridge processes
    # must inherit these BEFORE rclpy.init(). Never default to production ROS
    # domain 0 when the test directly commands drive wheel velocity.
    os.environ["ROS_DOMAIN_ID"] = str(args.ros_domain_id)
    os.environ.setdefault("GZ_PARTITION",
                          f"scrobot_mobility_{os.getuid()}_{args.ros_domain_id}")
    lab = Lab(attach=args.attach)
    httpd = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    httpd.lab = lab
    url = f"http://127.0.0.1:{args.port}"
    print(f"Mobility Lab: {url}")
    print(f"ROS_DOMAIN_ID={os.environ['ROS_DOMAIN_ID']}  GZ_PARTITION={os.environ['GZ_PARTITION']}")
    print(f"Recording: {OUTPUT}")
    if not args.no_browser:
        webbrowser.open_new_tab(url)
    try:
        httpd.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
        lab.close()


if __name__ == "__main__":
    main()
